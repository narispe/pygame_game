import pygame
import numpy as np
from time import sleep
from func import randpoint, randcolor, vect_vel

XMAX = 1280
YMAX = 720
FPS = 24
WIDTH = 1
N = 100
VEL = 600
CX = int(XMAX/2)
CY = int(YMAX/2)
pygame.display.init()
screen = pygame.display.set_mode((XMAX, YMAX))
screen.fill((0, 0, 0))
pygame.display.set_caption('LINES')


def print_random(u1):
    global WIDTH, N
    if N > 0:
        u2 = randpoint(XMAX, YMAX)
        rgb = randcolor()
        pygame.draw.line(screen, rgb, u1, u2, WIDTH)
        pygame.display.flip()
        sleep(1/FPS)
        N -= 1
        return u2


def draw_moving(v1, v2, rgb, rap):
    global FPS, WIDTH, N
    dif = v2-v1
    vel = vect_vel(dif, rap/FPS)
    t = abs(int(dif[0]/vel[0]))
    for i in range(1, t+1):
        pygame.draw.line(screen, rgb, v1, np.round(i*vel+v1, 0), WIDTH)
        pygame.display.flip()
        sleep(1/FPS)
    pygame.draw.line(screen, rgb, v1, v2, WIDTH)
    pygame.display.flip()
    sleep(1/FPS)


def draw_random(u1, rap):
    global N
    if N > 0:
        u2 = randpoint(XMAX, YMAX)
        rgb = randcolor()
        draw_moving(u1, u2, rgb, rap)
        N -= 1
        return u2


def main():
    u1 = randpoint(XMAX, YMAX)

    while True:
        # u1 = print_random(u1)
        u1 = draw_random(u1, VEL)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
            if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                pygame.quit()  # sys.exit() if sys is imported
            if event.type == pygame.KEYDOWN and event.key == pygame.K_RETURN:
                screen.fill((0, 0, 0))
                main()  # reset the program by execute the program again


if __name__ == '__main__':
    main()
