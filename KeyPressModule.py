# Reused file, from monemati/PX4-ROS2-Gazebo-YOLOv8 (Mostafa Nemati, 2023); not used
# by rdsea/lahis. Neither upstream repository declares a licence, so their code is
# all rights reserved by its authors; a licence has been asked for.

import pygame

def init():
    pygame.init()
    win = pygame.display.set_mode((200, 200))

def getKey(keyName):
    ans = False
    for eve in pygame.event.get(): pass
    keyInput = pygame.key.get_pressed()
    myKey = getattr(pygame,'K_{}'.format(keyName))
    if keyInput[myKey]:
        ans = True
    pygame.display.update()
    return ans

if __name__ == '__main__':
    init()
