# Reused code. Started from uav_camera_det.py of monemati/PX4-ROS2-Gazebo-YOLOv8
# (Mostafa Nemati, 2023), which is based on the ROS 2 webcam subscriber example of
# Addison Sears-Collins (https://automaticaddison.com), by way of the fork
# nguu0123/PX4-ROS2-Gazebo-YOLOv8. Neither upstream repository declares a licence,
# so their code is all rights reserved by its authors; a licence has been asked for.
# rdsea/lahis replaces this node if none is given.
# Kept from upstream: subscribing to the drone's camera and running YOLOv8 on each
# frame.
# Added for rdsea/lahis (SAR laHIS): posting each frame's detections with the
# drone's pose to the data aggregation service, OpenTelemetry tracing, one node per
# drone in a swarm, a buffered sender, resource attributes on each frame.

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import collections
import threading
import time
import os
import json
import cv2
import requests
from ultralytics import YOLO

from px4_msgs.msg import VehicleLocalPosition

try:
    from resource_probe import stamp as stamp_resources  # GPU/CPU/RAM/net on drone.frame
except Exception:  # keep the node working if the probe (or psutil/pynvml) is absent
    def stamp_resources(span):
        return None

# OpenTelemetry — set up at module load so RequestsInstrumentor wraps every
# outbound POST. The W3C traceparent header is injected automatically, so the
# data aggregation service's /receive_detection span chains to ours.
from opentelemetry import context as otel_context
from opentelemetry import trace
from opentelemetry.sdk.resources import Resource
from opentelemetry.sdk.trace import TracerProvider
from opentelemetry.sdk.trace.export import BatchSpanProcessor
from opentelemetry.exporter.otlp.proto.grpc.trace_exporter import OTLPSpanExporter
from opentelemetry.instrumentation.requests import RequestsInstrumentor

SERVICE_NAME = "drone_yolo_service"
OTEL_ENDPOINT = os.getenv("OTEL_EXPORTER_OTLP_ENDPOINT_GRPC")

# Swarm identity. DRONE_ID labels every detection/span; DRONE_NS is the PX4
# uXRCE-DDS namespace (e.g. "px4_1") so a per-drone node subscribes to that
# vehicle's topics. Defaults reproduce the single-drone (un-namespaced) path.
DRONE_ID = int(os.getenv("DRONE_ID", "1"))
DRONE_NS = os.getenv("DRONE_NS", "").strip("/")

_resource = Resource(attributes={"service.name": SERVICE_NAME, "drone.id": DRONE_ID})
_provider = TracerProvider(resource=_resource)
if OTEL_ENDPOINT:
    _provider.add_span_processor(
        BatchSpanProcessor(OTLPSpanExporter(endpoint=OTEL_ENDPOINT, insecure=True))
    )
trace.set_tracer_provider(_provider)
tracer = trace.get_tracer(__name__)

BACKEND_ORIGIN = os.getenv("BACKEND_ORIGIN", "")

# Store-and-forward buffer. The vehicle sweeps beyond the 200 m comm range in
# the mission brief, and until now a POST that failed simply lost the frame:
# one `requests.post(timeout=2)`, exception swallowed, detection gone. Worse,
# the POST ran inline in the ROS image callback on the single-threaded
# executor, so backend latency throttled the perception rate itself and the
# dropped frames were invisible -- the only symptom was a lower detection
# count, which is indistinguishable from a quieter flight.
DETECTION_QUEUE_MAX = int(os.getenv("SAR_DETECTION_QUEUE_MAX", "256"))
DETECTION_POST_TIMEOUT_S = float(os.getenv("SAR_DETECTION_POST_TIMEOUT_S", "2"))
# Pause before retrying a failed send, so an unreachable backend is retried
# rather than spun against. Without it the sender burns a core re-POSTing the
# same payload thousands of times a second for the length of the outage.
DETECTION_RETRY_BACKOFF_S = float(os.getenv("SAR_DETECTION_RETRY_BACKOFF_S", "1"))


def _stamp_peer_service(span, request):
    """Mark HTTP client spans to the data aggregation service as a cross-tier edge.

    Same idiom as perception_loop.py: the drone (edge) posting to the data
    aggregation service (cloud) is a genuine cross-tier interaction, and stamping peer.service is
    what makes the normalizer treat it as an m_con edge. Without it every one
    of these spans is skipped for want of a target -- which is why the whole
    detection firehose contributed nothing to connectivity while m_con rested
    on the perception loop's poll alone.

    We stamp the request span, not drone.frame: the frame span also wraps
    YOLOv8 inference, and a duration measures whichever activity dominates it.
    The request span's duration is the network round-trip and nothing else --
    the wait in the store-and-forward buffer is deliberately outside it, and is
    measured at the far end as detection age instead.
    """
    try:
        if span is not None and BACKEND_ORIGIN and str(
            getattr(request, "url", "")
        ).startswith(BACKEND_ORIGIN):
            span.set_attribute("peer.service", "data_aggregation_service")
    except Exception:  # never let telemetry tagging break a send
        pass


RequestsInstrumentor().instrument(request_hook=_stamp_peer_service)

class UAVCameraDetector(Node):
    def __init__(self):
        super().__init__(f'uav_camera_detector_{DRONE_ID}')
        self.bridge = CvBridge()
        self.drone_id = DRONE_ID

        # Per-drone topic prefix. Empty namespace keeps the legacy relative
        # 'camera' / '/fmu/...' topics; a namespace (e.g. px4_1) scopes both.
        pfx = f"/{DRONE_NS}" if DRONE_NS else ""
        camera_topic = os.getenv("CAMERA_TOPIC") or (f"{pfx}/camera" if DRONE_NS else "camera")
        lpos_topic = f"{pfx}/fmu/out/vehicle_local_position"

        # Load YOLO model
        self.model = YOLO('yolov8n.pt')  # Adjust path if needed

        # Subscribe to ROS image topic
        self.subscription = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            10)
        self.get_logger().info(
            f"YOLO node (drone {DRONE_ID}, ns='{DRONE_NS or '-'}') subscribed to '{camera_topic}'")

        # Backend detection receiver endpoint
        self.backend_origin = os.getenv('BACKEND_ORIGIN')
        self.backend_url = self.backend_origin + '/receive_detection'
        self.get_logger().info(f"Backend URL set to: {self.backend_url}")

        # Bounded drop-oldest buffer drained by one sender thread. Bounded
        # because an unbounded one turns a comm outage into an OOM on the
        # vehicle; drop-oldest because for search coverage the freshest frame
        # is the useful one. Every drop is counted and published on the frame
        # span, so a saturated link shows up as a number rather than as a
        # mysteriously quiet flight.
        self._queue = collections.deque(maxlen=DETECTION_QUEUE_MAX)
        self._queue_cv = threading.Condition()
        self._stop = threading.Event()
        self._dropped = 0
        self._sent = 0
        self._send_failed = 0
        self._sender = threading.Thread(
            target=self._sender_loop, name="detection-sender", daemon=True)
        self._sender.start()
        self.get_logger().info(
            f"Detection sender started (buffer={DETECTION_QUEUE_MAX}, "
            f"timeout={DETECTION_POST_TIMEOUT_S}s)")


        self.show_window = os.getenv('UAV_CAMERA_SHOW', '1') != '0'
        if self.show_window:
            cv2.namedWindow('UAV YOLO', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('UAV YOLO', 960, 540)

        # Latest drone NED pose (None until first lpos arrives).
        self.pose = None
        lpos_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            VehicleLocalPosition,
            lpos_topic,
            self._on_lpos,
            lpos_qos,
        )

    def _enqueue(self, payload, ctx):
        """Hand a payload to the sender thread. Never blocks the ROS callback."""
        with self._queue_cv:
            dropped = len(self._queue) == self._queue.maxlen
            self._queue.append((payload, ctx))  # deque evicts the oldest itself
            if dropped:
                self._dropped += 1
            self._queue_cv.notify()
            return len(self._queue), dropped

    def _sender_loop(self):
        """Drain the buffer, one POST at a time, off the executor thread."""
        while not self._stop.is_set():
            with self._queue_cv:
                while not self._queue and not self._stop.is_set():
                    self._queue_cv.wait(timeout=0.5)
                if not self._queue:
                    continue
                payload, ctx = self._queue.popleft()
            # POST outside the lock so the callback can keep enqueuing. The
            # captured context makes the request span a child of the frame that
            # produced it, so a detection held through an outage still shows
            # which frame it came from.
            token = otel_context.attach(ctx) if ctx is not None else None
            try:
                response = requests.post(
                    self.backend_url, json=payload,
                    timeout=DETECTION_POST_TIMEOUT_S)
                self._sent += 1
                self.get_logger().debug(
                    f"Backend response: {response.status_code}")
            except Exception as e:  # noqa: BLE001 - a lost send must not kill the sender
                # Put it back rather than lose it: this is the whole point of
                # storing and forwarding. Dropping here instead cost 196
                # detections across three drones during a six-second backend
                # restart, with the buffer almost empty (depth 1 of 256) -- the
                # capacity to hold them existed and went unused. Requeued at the
                # front to keep order; if the buffer has filled during the
                # outage the newest data wins and this one is counted dropped,
                # which is the same drop-oldest rule the deque applies.
                self._send_failed += 1          # counts attempts, not lost rows
                with self._queue_cv:
                    if len(self._queue) < self._queue.maxlen:
                        self._queue.appendleft((payload, ctx))
                    else:
                        self._dropped += 1
                self.get_logger().warning(
                    f"Detection POST failed ({e}); retrying in "
                    f"{DETECTION_RETRY_BACKOFF_S}s, buffered={len(self._queue)}")
                self._stop.wait(DETECTION_RETRY_BACKOFF_S)
            finally:
                if token is not None:
                    otel_context.detach(token)

    def shutdown(self):
        """Stop the sender, giving buffered detections a chance to drain."""
        self._stop.set()
        with self._queue_cv:
            self._queue_cv.notify_all()
        self._sender.join(timeout=5)
        if self._queue:
            self.get_logger().warning(
                f"{len(self._queue)} detection(s) undelivered at shutdown")

    def _on_lpos(self, msg):
        if not (msg.xy_valid and msg.z_valid):
            return
        self.pose = {
            "n": float(msg.x),
            "e": float(msg.y),
            "d": float(msg.z),
            "yaw": float(msg.heading),
            "valid": True,
        }

    def image_callback(self, msg):
        with tracer.start_as_current_span("drone.frame") as frame_span:
            frame_span.set_attribute("drone.id", self.drone_id)
            stamp_resources(frame_span)  # shared-GPU util/mem + host CPU/RAM/net
            self.get_logger().info("Image received")

            try:
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception as e:
                frame_span.set_attribute("outcome", "cv_bridge_error")
                frame_span.record_exception(e)
                self.get_logger().error(f"cv_bridge conversion failed: {e}")
                return

            try:
                with tracer.start_as_current_span("drone.yolo_inference") as inf_span:
                    start_time = time.time()
                    results = self.model(cv_image)
                    end_time = time.time()
                    inf_span.set_attribute("inference.duration_ms", round((end_time - start_time) * 1000, 2))
                self.get_logger().info("YOLO inference completed")
            except Exception as e:
                frame_span.set_attribute("outcome", "yolo_error")
                frame_span.record_exception(e)
                self.get_logger().error(f"YOLO inference failed: {e}")
                return

            result = results[0]
            speed_info = result.speed
            detections = result.boxes

            formatted_detections = []
            if detections and len(detections.xyxy) > 0:
                for i, box in enumerate(detections.xyxy):
                    x1, y1, x2, y2 = map(float, box[:4])
                    conf = float(detections.conf[i])
                    cls = int(detections.cls[i])
                    label = self.model.names.get(cls, f"class_{cls}")
                    formatted_detections.append({
                        "class_id": cls,
                        "class_name": label,
                        "confidence": round(conf, 4),
                        "bbox": [x1, y1, x2, y2]
                    })

            frame_span.set_attribute("detection.count", len(formatted_detections))

            payload = {
                "drone_id": self.drone_id,
                "timestamp": time.time(),
                "inference_time_ms": round((end_time - start_time) * 1000, 2),
                "speed": {
                    "preprocess": round(speed_info['preprocess'], 2),
                    "inference": round(speed_info['inference'], 2),
                    "postprocess": round(speed_info['postprocess'], 2)
                },
                "pose": self.pose,
                "detections": formatted_detections
            }

            if self.show_window:
                annotated = result.plot()
                cv2.imshow('UAV YOLO', annotated)
                cv2.waitKey(1)

            self.get_logger().debug(json.dumps(payload, indent=2))

            # Hand off to the sender thread and return. The callback must not
            # wait on the network: this executor is single-threaded, and a
            # blocking POST here stalls the next image callback -- the camera
            # subscription is depth 10, so frames were silently dropped in DDS
            # whenever the backend was slow.
            depth, dropped = self._enqueue(payload, otel_context.get_current())
            frame_span.set_attribute("outcome", "queued")
            frame_span.set_attribute("detection.queue_depth", depth)
            frame_span.set_attribute("detection.queue_dropped_total", self._dropped)
            frame_span.set_attribute("detection.send_failed_total", self._send_failed)
            if dropped:
                frame_span.set_attribute("detection.queue_overflow", True)
                self.get_logger().warning(
                    f"detection buffer full ({DETECTION_QUEUE_MAX}); "
                    f"dropped oldest ({self._dropped} total)")

def main(args=None):
    rclpy.init(args=args)
    node = UAVCameraDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received, shutting down node.")
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
