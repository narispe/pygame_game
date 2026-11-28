from random import randint, random
import numpy as np


def to_deg(rad, decim=0):
    return np.round(rad*(180/np.pi), decim)


def to_point(vect, CX, CY, s=1):
    return np.round((CX + vect[0]*s, CY - vect[1]*s))


def to_vect(point, CX, CY, s=1):
    return np.round(np.array([(point[0]-CX)/s, (CY-point[1])/s, 0]))


def int_vect(v):
    return (int(v[0]), int(v[1]))


def ang_vect(vec):
    # if np.isnan(vec[0]) or np.isnan(vec[1]):
    # #     print(vec)
    #     vec = np.nan_to_num(vec)
    ang = 0
    if vec[0] != 0:
        ang = np.arctan(vec[1]/vec[0])
        if int(vec[0]/abs(vec[0])) < 0:
            ang += np.pi
    elif vec[1] != 0:
        ang = (vec[1]//abs(vec[1]))*(np.pi/2)

    if ang < 0:
        ang += 2*np.pi
    return ang


def vect_vel(vect_dir, rap):
    if np.linalg.norm(vect_dir) > 0:
        ang = ang_vect(vect_dir)
        return rap*np.array([np.cos(ang), np.sin(ang)])
    else:
        return np.array([0, 0])


def descomp(v, n):  # vector velocidad en coorderanas c/r eje normal
    ang = ang_vect(v)-ang_vect(n)
    norm = np.linalg.norm(v)
    return norm*np.cos(ang), norm*np.sin(ang)


def impulse(n, c1, c2, e=1):
    v1_n, v1_t = descomp(c1.vel, n)
    v2_n, v2_t = descomp(c2.vel, n)
    m1, m2 = c1.radio**2, c2.radio**2
    p_ini = m1*v1_n + m2*v2_n
    i1 = (e*m2*(v2_n-v1_n) + p_ini)/(m1+m2)
    i2 = (e*m1*(v1_n-v2_n) + p_ini)/(m1+m2)
    v1_r, v2_r = np.array([i1, v1_t]), np.array([i2, v2_t])
    rap_1, rap_2 = np.linalg.norm(v1_r), np.linalg.norm(v2_r)
    ang = ang_vect(n)
    ang_1, ang_2 = ang_vect(v1_r) + ang, ang_vect(v2_r) + ang
    new_v1 = rap_1*np.array([np.cos(ang_1), np.sin(ang_1)])
    new_v2 = rap_2*np.array([np.cos(ang_2), np.sin(ang_2)])
    return new_v1, rap_1, new_v2, rap_2


def randcolor():
    r = randint(0, 255)
    g = randint(0, 255)
    b = randint(0, 255)
    return (r, g, b)


def randdir():
    theta = random()*2*np.pi
    return np.array([np.cos(theta), np.sin(theta)])


def randpoint(XMAX, YMAX):
    x = randint(0, XMAX)
    y = randint(0, YMAX)
    return np.array([x, y])


def f(q, L1, L2):
    q1, q2 = q[0][0], q[1][0]
    cosQ1, sinQ1 = np.cos(q1), np.sin(q1)
    cosQ2, sinQ2 = np.cos(q2), np.sin(q2)
    F = np.array([[cosQ1*L1+L2*(cosQ1*cosQ2-sinQ1*sinQ2)],
                  [L1*sinQ1+L2*(cosQ2*sinQ1+cosQ1*sinQ2)],
                  [0],
                  [1]])
    return F


def jacob(q, L1, L2):
    q1, q2 = q[0][0], q[1][0]
    cosQ1, sinQ1 = np.cos(q1), np.sin(q1)
    cosQ2, sinQ2 = np.cos(q2), np.sin(q2)
    j = np.array([[-L1*sinQ1+L2*(-cosQ2*sinQ1-cosQ1*sinQ2),
                   L2*(-cosQ2*sinQ1-cosQ1*sinQ2)],
                  [L1*cosQ1+L2*(cosQ1*cosQ2-sinQ1*sinQ2),
                   L2*(cosQ1*cosQ2-sinQ1*sinQ2)],
                  [0, 0],
                  [0, 0]])
    return j


def inv_cinem(P, q_k, E, L1, L2):
    i = 1
    P = np.array([[P[0]], [P[1]], [0], [1]])
    q_k = np.array([[q_k[0]], [q_k[1]]])
    p_k = f(q_k, L1, L2)
    dif_p = P - p_k
    error = np.linalg.norm(dif_p)
    correc = np.dot(np.linalg.pinv(jacob(q_k, L1, L2)), dif_p)
    q_k = q_k + correc
    while error > E:
        i += 1
        p_k = f(q_k, L1, L2)
        dif_p = P - p_k
        error = np.linalg.norm(dif_p)
        correc = np.dot(np.linalg.pinv(jacob(q_k, L1, L2)), dif_p)
        q_k = q_k + correc
    q_k %= 2*np.pi
    return np.reshape(q_k, (1, 2))[0]

# n = np.array([-1,0]) #dif centros
# d1 = np.array([-1,0])
# d2 = np.array([0,-1])
# print(d1,d2)
# print(impulse(_vect([1,0]))
# print(ang_vect([0,1]))
# print(ang_vect([-1,0]))
# print(ang_vect([0,-1]))n,d1,d2))
# print(ang

# x_e = np.array([0, 0.5])
# x_e = to_vect((640,300),400,400)
# print(x_e)
# q_0 = (0, 0)
# q = inv_cinem((-0.5,-0.5), (np.pi,0), 0.5, 0.6, 0.4)
# print(f"rad: {q}")
# print(f"deg: {np.round((180/np.pi)*q)}")
