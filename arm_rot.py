import pygame as pg
import numpy as np
from func import to_point, to_vect, inv_cinem
XMAX, YMAX = 800, 800
CX, CY = int(XMAX/2), int(YMAX/2)
FPS = 60

L1 = 200
Q1 = 0
W1 = 0.1/FPS

L2 = 180
Q2 = 0
W2 = 0.2/FPS

pg.init()
screen = pg.display.set_mode((XMAX, YMAX))
screen.fill((0, 0, 0))
pg.display.set_caption('ROBOT')
clock = pg.time.Clock()


P1_F1 = np.array([L1, 0, 0])
P2_F2 = np.array([L2, 0, 0])


def update():
    global Q1, Q2, P1_F1, P1_F0, P2_F2, P2_F1, P2_F0
    cos_Q1, sin_Q1 = np.cos(Q1), np.sin(Q1)
    cos_Q2, sin_Q2 = np.cos(Q2), np.sin(Q2)
    R0_1 = np.array([[cos_Q1, -sin_Q1, 0],
                    [sin_Q1, cos_Q1, 0],
                    [0,     0,      1]])
    R1_2 = np.array([[cos_Q2, -sin_Q2, 0],
                    [sin_Q2, cos_Q2, 0],
                    [0,     0,      1]])
    P1_F0 = np.dot(R0_1, P1_F1)
    P2_F1 = np.dot(R1_2, P2_F2)
    P2_F0 = np.dot(R0_1, P2_F1) + P1_F0
    Q1 = round(Q1, 4)
    if abs(Q1) >= (2*np.pi) or Q1 < 0:
        Q1 = round(abs(Q1 % (2*np.pi)), 4)
    Q2 = round(Q2, 4)
    if (Q2) >= (2*np.pi) or Q2 < 0:
        Q2 = round(abs(Q2 % (2*np.pi)), 4)


def main():
    global Q1, Q2, L1, L2, CX, CY
    running = True
    moving, move1, move2 = False, False, False
    D1, D2 = 0, 0
    while running:
        for event in pg.event.get():
            if event.type == pg.QUIT \
                    or event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE:
                pg.quit()
                running = False
            if event.type == pg.KEYDOWN and event.key == pg.K_RETURN:
                main()

            if event.type == pg.MOUSEBUTTONDOWN:
                mouse_pos = pg.mouse.get_pos()
                p = to_vect(mouse_pos, CX, CY)
                ratio = np.linalg.norm(p)
                if ratio <= L1+L2 and ratio >= L1-L2:
                    q = np.round(inv_cinem(p, (Q1, Q2), 0.5, L1, L2), 4)
                    angs = np.round(q*(180/np.pi))
                    moving, move1, move2 = True, True, True
                    print("MOVING TO", p, angs)
                else:
                    print("INVALID")

            if event.type == pg.KEYDOWN:
                if event.key == pg.K_UP:
                    D1 = W1
                elif event.key == pg.K_DOWN:
                    D1 = -W1
                elif event.key == pg.K_RIGHT:
                    D2 = W2
                elif event.key == pg.K_LEFT:
                    D2 = -W2
                elif event.key == pg.K_SPACE:
                    moving, move1, move2 = False, False, False
                    D1, D2 = 0, 0

        if moving:
            # print(Q1,Q2,q)
            if move1:
                if q[0]-0.005 <= Q1 <= q[0]+0.005:
                    D1 = 0
                    move1 = False
                    print("FINISH MOVE 1")
                else:
                    R = q[0]-Q1
                    L = round(2*np.pi+Q1-q[0], 4)
                    if L < R:
                        D1 = -W1
                    elif R < L:
                        D1 = W1
            if move2:
                if q[1]-0.005 <= Q2 <= q[1]+0.005:
                    D2 = 0
                    move2 = False
                    print("FINISH MOVE 2")
                else:
                    R = q[1]-Q2
                    L = round(2*np.pi+Q2-q[1], 4)
                    if L < R:
                        D2 = -W2
                    elif R < L:
                        D2 = W2

            if not move1 and not move2:
                moving = False

                print("FINISH")
                print(f"ERROR: {np.linalg.norm(P2_F0-p)}")

        Q1 += D1
        Q2 += D2
        update()
        p1 = to_point(P1_F0, CX, CY)
        p2 = to_point(P2_F0, CX, CY)
        pg.draw.line(screen, (255, 255, 255), (CX, CY), p1, 10)  # ARM 1
        pg.draw.line(screen, (255, 255, 255), p1, p2, 10)       # ARM 2
        pg.draw.circle(screen, (0, 0, 255), p1, 10)
        pg.draw.circle(screen, (255, 0, 0), p2, 10)

        if pg.display.get_init():
            pg.display.flip()
            clock.tick(FPS)
            screen.fill((0, 0, 0))


if __name__ == '__main__':
    main()
