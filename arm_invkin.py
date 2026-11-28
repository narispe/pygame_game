import pygame as pg
import numpy as np
from func import to_point, to_vect, inv_cinem, to_deg
XMAX, YMAX = 800, 800
CX, CY = int(XMAX/2), int(YMAX/2)
FPS = 60

L1 = 200
Q1 = np.pi/2
W1 = 0.1/FPS
E1 = 0.05

L2 = 180
Q2 = 0
W2 = 0.2/FPS
E2 = 0.05


pg.init()
screen = pg.display.set_mode((XMAX, YMAX))
screen.fill((0, 0, 0))
pg.display.set_caption('ROBOT')
clock = pg.time.Clock()


P1_F1 = np.array([L1, 0, 0])
P2_F2 = np.array([L2, 0, 0])
Q = np.array([Q1, Q2])


def update():
    global Q, P1_F1, P1_F0, P2_F2, P2_F1, P2_F0
    cos_Q1, sin_Q1 = np.cos(Q[0]), np.sin(Q[0])
    cos_Q2, sin_Q2 = np.cos(Q[1]), np.sin(Q[1])
    R0_1 = np.array([[cos_Q1, -sin_Q1, 0],
                    [sin_Q1, cos_Q1, 0],
                    [0,     0,      1]])
    R1_2 = np.array([[cos_Q2, -sin_Q2, 0],
                    [sin_Q2, cos_Q2, 0],
                    [0,     0,      1]])
    P1_F0 = np.dot(R0_1, P1_F1)
    P2_F1 = np.dot(R1_2, P2_F2)
    P2_F0 = np.dot(R0_1, P2_F1) + P1_F0
    Q = np.round(abs(Q % (2*np.pi)), 4)


Q = np.array([Q1, Q2])
D = np.array([0.0, 0.0])


def main():
    global Q, D, CX, CY, E1, E2
    running, moving, move1, move2 = True, False, False, False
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
                    moving, move1, move2 = True, True, True
                    q = np.round(inv_cinem(p, Q, 0.5, L1, L2), 4)
                    print("MOVING", Q, "TO", q,  p)

                    # if q[0]-(Q[0]+np.pi/4)<=q[0]-(Q[0]-np.pi/4):
                    #     D[0] = W1
                    # else:
                    #     D[0]  =-W1
                    # if q[1]-(Q[1]+np.pi/4)<=q[1]-(Q[1]-np.pi/4):
                    #     D[1] = W2
                    # else:
                    #     D[1] = -W2
                    R1 = max(q[0],  Q[0]) - min(q[0], Q[0])
                    R2 = max(q[1],  Q[1]) - min(q[1], Q[1])
                    L1, L2 = 2*np.pi-R1, 2*np.pi-R2
                    if L1 <= R1:
                        D[0] = W1
                    elif L1 > R1:
                        D[0] = -W1
                    if L2 <= R2:
                        D[1] = W2
                    elif L2 > R2:
                        D[1] = -W2
                else:
                    print("INVALID")

            if event.type == pg.KEYDOWN:
                if event.key == pg.K_UP:
                    D[0] = W1
                elif event.key == pg.K_DOWN:
                    D[0] = -W1
                    print(D)
                elif event.key == pg.K_RIGHT:
                    D[1] = W2
                    print(D)
                elif event.key == pg.K_LEFT:
                    D[1] = -W2
                    print(D)
                elif event.key == pg.K_SPACE:
                    moving, move1, move2 = False, False, False
                    D = np.array([0.0, 0.0])
                    print("STOPED")
                print(D)

        if moving:
            if move1 and q[0]-E1 <= Q[0] <= q[0]+E1:
                move1 = False
                print("FINISH MOVE 1")
                D[0] = 0
            if move2 and q[1]-E2 <= Q[1] <= q[1]+E2:
                move2 = False
                print("FINISH MOVE 2")
                D[1] = 0
            if not move1 and not move2:
                moving = False
                print("FINISH")
                print(f"ERROR: {np.linalg.norm(P2_F0-p)}")
        # print(D)
        Q += D
        # print(Q)
        update()
        p1, p2 = to_point(P1_F0, CX, CY), to_point(P2_F0, CX, CY)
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
