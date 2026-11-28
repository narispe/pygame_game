import pygame as pg
import numpy as np
from scipy.integrate import odeint
import matplotlib.pyplot as plt

XMAX, YMAX = 1200, 900
CX, CY = int(XMAX/2), int(YMAX/2)
FPS = 60        # MUESTREO = 1/FPS
SCALE = 500     #1 m -> 500 p // 1 p -> 2 mm
L = 0.2
W = 0.1
H = 0.15
r = 0.04
m = 2
J = (m/12)*(L**2 + W**2)
c = 30
b = 40
T_max = 18                  # MAX TOTAL ABSOLUTO
T = np.array([0.00, 0.00])  # 0->L 1->R
d_m = np.array([0.1, 0.1])  # cambio de torque flechas up/down
d_r = np.array([3, -3])     # cambio de torque flechas right/left
DISKVEL = 1
pg.init(), pg.font.init()
screen = pg.display.set_mode((XMAX,YMAX))
pg.display.set_caption('SIMULACION ROBOT DE TRACCION DIFERENCIAL')
fuente = pg.font.SysFont('Lucida', 25)
clock = pg.time.Clock()
screen.fill((0,0,0))
DATA = [[], [], [], [], [], [], [], [], [], [], []]

def d_dt(state, t): # 0->x 1->y 2->0 3->v 4->w
    global T
    dx = state[3]*np.cos(state[2])
    dy = state[3]*np.sin(state[2])
    do = state[4]
    dv = (1/m)*(-c*state[3] + (T[1] + T[0])/r)
    dw = (1/J)*(-b*state[4] + (W/(2*r))*(T[1]-T[0]))
    return [dx, dy, do, dv, dw]

def Rot(sr, ang):   # Matriz de rot S_r -> S_o
    vect_sr = np.array([sr[0], sr[1]])
    c, s = np.cos(ang), np.sin(ang)
    R = np.array([[c, -s],
                    [s, c]])
    return R.dot(vect_sr)

def to_point(vect): # Transforma vector en plano a punto pixel en pantalla
    return np.round((CX + vect[0]*SCALE, CY - vect[1]*SCALE))

def to_vect(point): # Transforma punto pixel en pantalla a vector en plano
    return np.round(np.array([(point[0]-CX)/SCALE, (CY-point[1])/SCALE]), 5)

class Robot:
    def __init__(self): # 0->x   1->y    2->0    3->v    4->w
        self.status = np.array([0.0, 0.0, 0.0, 0.0, 0.0])
        self.color = (255, 255, 255)
    
    def get_vertex(self, state): # Devuele pixeles de vertices segun vector state
        global T
        center, ang = (state[0], state[1]), state[2]
        top_l = to_point(center + Rot([L/2, W/2], ang))
        bot_l = to_point(center + Rot([-L/2, W/2], ang))
        bot_r = to_point(center + Rot([-L/2, -W/2], ang))
        top_r = to_point(center + Rot([L/2, -W/2], ang))
        front = to_point(center + Rot([L/2, 0], ang))
        vxts = [top_l, bot_l, bot_r, top_r, to_point(center), front]
        return vxts
    
    def check_wall(self): # Predice vertices en 5 ciclos; si sale de pantalla frena
        global T
        prediction = np.round(odeint(d_dt, self.status, np.linspace(0, 5/FPS))[-1], 7)
        vrts = self.get_vertex(prediction)
        for vertex in vrts:
            if vertex[0]<0 or vertex[0]>XMAX or vertex[1]<0 or vertex[1]>YMAX:
                T -= T
                return 

    def update_draw(self): # Actualiza vector de estado, corrige angulo y dibuja en screen
        global T
        self.check_wall()
        self.status = np.round(odeint(d_dt, self.status, np.linspace(0, 1/FPS))[-1], 7)
        if self.status[2]>np.pi:
            self.status[2] -= 2*np.pi
        elif self.status[2]<-np.pi:
            self.status[2] += 2*np.pi
        vxts = self.get_vertex(self.status)
        pg.draw.line(screen, self.color, vxts[0], vxts[1])
        pg.draw.line(screen, self.color, vxts[1], vxts[2])
        pg.draw.line(screen, self.color, vxts[2], vxts[3])
        pg.draw.line(screen, self.color, vxts[3], vxts[0])
        pg.draw.line(screen, self.color, vxts[4], vxts[5])

    def info(self): # Retorna vector estado en formato para display en screen
        x, y, o  = round(self.status[0], 2), round(self.status[1], 2), round(np.rad2deg(self.status[2]))
        v, w = round(self.status[3], 2), round(np.rad2deg(self.status[4]))
        return [f"X: {x} m", f"Y: {y} m", f"\u03B8: {o}°", f"V: {v} m/s", f"W: {w} °/s"]
    
    def direct_kin(self, q): # 0->v  1-w  //  0->dx  1->dy  2->dO
        global T
        ang = self.status[2]
        F = np.array([[np.cos(ang)/FPS, 0],
                        [np.sin(ang)/FPS, 0],
                        [0, 1/FPS]])
        return np.dot(F, q)

    def pseudoinv(self, q):
        ang = self.status[2]
        jacob = np.array([[np.cos(ang)/FPS, 0],
                            [np.sin(ang)/FPS, 0],
                            [0, 1/FPS]]) 
        mp = np.linalg.pinv(jacob)
        return mp

    def inv_kin(self, ball, E=0.001, steps=10): # 0->dX  1->dy  2->dO  //  0->v  1-w // 0->tl  1->tr 
        global T, T_max
        center = (self.status[0], self.status[1])                            # vect centro rdt
        ang = np.arctan2(ball.center[1]-center[1], ball.center[0]-center[0]) # ang objetivo 
        vect_dir = (ball.center - center) - Rot([ball.radio + L/2,0], ang)   # vect dirreccion objetivo
        dist = np.linalg.norm(vect_dir)
        if dist>E:
            dif_ang = ang-self.status[2] # Determina dif de angulo y corrige sentido de giro para eficacia
            if np.pi/2 <= ang <= np.pi and -np.pi <= self.status[2] <= -np.pi/2: # III->II
                dif_ang -= 2*np.pi
            if -np.pi<= ang<= -np.pi/2 and np.pi/2 <= self.status[2] <= np.pi: # II->III
                dif_ang += 2*np.pi
            Pf = np.array([vect_dir[0], vect_dir[1], dif_ang])/steps # Algoritmo de cinematica inversa
            q0 = np.array([self.status[3], self.status[4]])
            p = self.direct_kin(q0)
            dif_p = Pf - p
            q1 = q0 + np.dot(self.pseudoinv(q0), dif_p)
            T[0] =  -q1[1]*16 + q1[0]*(3/5)
            T[1] =  +q1[1]*16 + q1[0]*(3/5)
        else: 
            T -= T

class Ball:
    def __init__(self, center, radio, vel, ang, color):
        self.center = center
        self.radio = radio
        self.v = Rot([vel, 0], ang)
        self.color = color

    def update_draw(self): # Actualizacion posicion (cinematica) y dibuja
        self.center += self.v/FPS
        pg.draw.circle(screen, self.color, to_point(self.center), self.radio*SCALE)

    def is_out(self): # Chequea si el centro sale de pantalla y devuelve bool
        pos = to_point(self.center)
        lim_der = pos[0] - self.radio >= XMAX 
        lim_izq = pos[0] + self.radio <= 0 
        lim_top = pos[1] + self.radio <= 0
        lim_bot = pos[1] - self.radio >= YMAX 
        return lim_der or lim_izq or lim_top or lim_bot

    def collide(self, ball2): # Chequea la colision de bordes con ball2
        ratio = self.radio + ball2.radio
        dist = np.linalg.norm(self.center - ball2.center)
        return dist < ratio

def display_info(time, info): # Handle para interfaz de info en screen
    global fired, auto
    s, m = round(time%60), int(time//60)
    screen.blit(fuente.render(f"TIME  {m} : {s}", True, (255, 255, 255)), (5,5))
    screen.blit(fuente.render(f"FPS  {round(clock.get_fps())}", True, (255, 255, 255)), (5,30))
    screen.blit(fuente.render(f"\u03C4l: {round(T[0],3)}", True, (255, 255, 255)), (5,YMAX-175))
    screen.blit(fuente.render(f"\u03C4r: {round(T[1],3)}", True, (255, 255, 255)), (5,YMAX-150))
    screen.blit(fuente.render(info[0], True, (255, 255, 255)), (5,YMAX-125))
    screen.blit(fuente.render(info[1], True, (255, 255, 255)), (5,YMAX-100))
    screen.blit(fuente.render(info[2], True, (255, 255, 255)), (5,YMAX-75))
    screen.blit(fuente.render(info[3], True, (255, 255, 255)), (5,YMAX-50))
    screen.blit(fuente.render(info[4], True, (255, 255, 255)), (5,YMAX-25))
    if fired:
        screen.blit(fuente.render("Reloading...", True, (255, 255, 255)), (XMAX-115,YMAX-50))
    else:
        screen.blit(fuente.render("Disk charged", True, (255, 255, 255)), (XMAX-115,YMAX-50))
    if auto:
        screen.blit(fuente.render("     AUTO MODE", True, (255, 255, 255)), (XMAX-135,YMAX-25))
    else:
        screen.blit(fuente.render("MANUAL MODE", True, (255, 255, 255)), (XMAX-135,YMAX-25))

def keyboard_input():
    global running, ingame, fired, auto # bools para control de flujo
    global RDT, disk, bola, T           # objects & var 

    for event in pg.event.get():
        if event.type == pg.QUIT or event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE: # Exit
            running = False
            pg.quit()

        if event.type == pg.KEYDOWN:
            if event.key == pg.K_s: # Freno de emergencia, desactiva auto mode
                auto = False
                T -= T
            elif event.key == pg.K_a: # Activa/desactiva auto mode y frena
                auto = not auto
                T -= T
            elif event.key == pg.K_SPACE and not fired: # Si no existe disco en pantalla, dispara uno desde el frente 
                fired = True
                origin = (RDT.status[0], RDT.status[1]) + Rot([L/2, 0], RDT.status[2])
                disk = Ball(origin, 0.02, DISKVEL, RDT.status[2], (0,0,255))
            elif not auto: # Control de torque manual
                aux = 0
                if event.key == pg.K_UP:
                    aux = d_m
                elif event.key == pg.K_DOWN:
                    aux = -d_m
                elif event.key == pg.K_RIGHT:
                    aux = d_r
                elif event.key == pg.K_LEFT:
                    aux = -d_r
                if np.sum(np.absolute(T+aux))<=T_max: # Seguro de torque maximo
                    T += aux
        if event.type == pg.MOUSEBUTTONDOWN: # Crea una bola en la pos del mouse al hacer click solo si no existia ya una
            if not ingame:
                ingame = True
                bola = Ball(to_vect(pg.mouse.get_pos()), 0.025, 0, 0, (255,0,0))

def main():
    global running, ingame, fired, auto # bools para control de flujo
    global RDT, disk, bola, T           # objects & var
    running, ingame, fired, auto = True, False, False, False
    RDT = Robot()
    while running:
        keyboard_input()
        if ingame:
            bola.update_draw()
            if auto:
                RDT.inv_kin(bola)
        if fired:
            disk.update_draw()
            if disk.is_out():
                fired = False
            elif ingame and disk.collide(bola):
                if auto:
                    T -= T
                fired, ingame = False, False
        T = np.round(T, 4)
        RDT.update_draw()
        display_info(pg.time.get_ticks()/1000, RDT.info())
        pg.display.flip()
        screen.fill((0,0,0))
        clock.tick(FPS)

if __name__ == '__main__':
    main()