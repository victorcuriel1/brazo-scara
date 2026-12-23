import math
import numpy as np
from typing import List, Tuple, Optional
from limits_parameters import LIMITS, l1, l2, l3, l4, a, b, c, d

# DH parametros
# Si-1 -> Si |     thetai     |    di   | ai | alphai
#-----------------------------------------------------------------------------
#    0 -> 1  |       q1       |    a    | l1 |   0
#    1 -> 2  | q2 + atan(c/d) |    b    | l2 |   pi
#    2 -> 3  |    atan(c/d)   | q3 + l3 |  0 |   0
#    3 -> 4  |   q4 + pi/2    |    l4   |  0 |   0

def DH(tita: float, d: float, a: float, alpha: float):
    ct = math.cos(tita)
    st = math.sin(tita)
    ca = math.cos(alpha)
    sa = math.sin(alpha)
    return np.array([[   ct,   -st*ca,    st*sa,   a*ct],
                     [   st,    ct*ca,   -ct*sa,   a*st],
                     [   0 ,     sa ,      ca ,     d  ],
                     [   0 ,     0  ,      0  ,     1  ]])

def fk(q1_deg, q2_deg, q3, q4_deg):
    q1 = math.radians(q1_deg)
    q2 = math.radians(q2_deg)
    q4 = math.radians(q4_deg)

    k2 = math.atan2(c, d)

    tita2 = q2 + k2 
    tita3 = k2 
    tita4 = q4 + math.pi/2

    A01 = DH(q1, a, l1, 0)
    A12 = DH(tita2, b, l2, math.pi)
    A23 = DH(tita3, q3 + l3, 0, 0)
    A34 = DH(tita4, l4, 0, 0)

    T04 = A01 @ A12 @ A23 @ A34
    R = T04[:3, :3]
    x = T04[0, 3]
    y = T04[1, 3]
    z = T04[2, 3]
    phi = math.atan2(R[1, 0], R[0, 0])

    return x, y, z, math.degrees(phi)

def ik(x, y, z, phi_deg, q_prev: Optional[List[float]] = None, limits: Optional[dict] = None, codo_estandar: Optional[str] = None):
    # Distancia y angulo por culpa del offset
    L = math.hypot(d, c)
    gamma = math.atan2(c, d)

    sols = []

    # Distancia extemo
    R = math.hypot(x, y)
    if R < 1e-9:
        return sols

    # ley de coseno (triang p/ q1)
    val = (R*R + l1*l1 - L*L) / (2 * R * l1)

    # Fuera de rango, sin solucion
    if abs(val) > 1.0 + 1e-9:
        return sols
    
    # Si no, es aceptable, redondeamos
    val = max(-1.0, min(1.0, val))

    alpha = math.atan2(y, x)
    beta = math.acos(val)

    # Dos codos
    q1_candidatos = [alpha + beta, alpha - beta]

    cos_theta2 = (R*R - l1*l1 - L*L) / (2 * l1 * L)

    if abs(cos_theta2) > 1.0 + 1e-9:
        return sols

    cos_theta2 = max(-1.0, min(1.0, cos_theta2))

    theta2_candidatos = [math.acos(cos_theta2), -math.acos(cos_theta2)]

    EPS_XY = 1e-6
    for q1 in q1_candidatos:
        for theta2 in theta2_candidatos:

            q2 = theta2 - gamma

            theta_link_abs = q1 + q2 + gamma  # = q1 + theta2

            x_hat = l1 * math.cos(q1) + L * math.cos(theta_link_abs)
            y_hat = l1 * math.sin(q1) + L * math.sin(theta_link_abs)

            err = math.hypot(x_hat - x, y_hat - y)
            if err > EPS_XY:
                continue

            z0 = a + b - l3 - l4

            q1_deg = math.degrees(q1)
            q2_deg = math.degrees(q2)
            q3_lineal = z0 - z
            q4_deg = 90 - phi_deg + q1_deg + q2_deg

            # Wraps
            def norm(a):
                return (a + 180.0) % 360.0 - 180.0

            def wrap_0_180(a):
                return a % 180.0 if a >= 0 else (a % 180.0 + 180.0) % 180.0

            sols.append((norm(q1_deg), norm(q2_deg), float(q3_lineal), wrap_0_180(q4_deg)))

    if q_prev is None:
        q_prev = [0.0, 0.0, 0.0, 0.0]

    q_optima = choose_solution(sols, q_prev=q_prev, limits=limits, codo_estandar=codo_estandar)

    return q_optima

def choose_solution(sols: List[Tuple[float,float,float,float]], q_prev: List[float], limits: Optional[dict]=None, codo_estandar: Optional[str]=None) -> Optional[Tuple[float,float,float,float]]:
   # Selecciona mejor solución segun (en orden de importancia):
   # - Los limites de los GDL
   # - Cambio articular total minimo desde q_prev
   # - Penalizar soluciones cercanas a los limites articulares

    if not sols:
        return None

    def in_limits(q):
        if not limits:
            return True
        keys = ['q1','q2','q3','q4']
        for val, k in zip(q, keys):
            if k in limits:
                mn, mx = limits[k]
                if val < mn - 1e-9 or val > mx + 1e-9:
                    return False
        return True

    candidatos = [tuple(map(float, s)) for s in sols if in_limits(s)]
    if not candidatos:
        return None
    q_optima = None
    mejor_score = float('inf')

    for q in candidatos:
        costo_cambio = sum(abs(qi - pi) for qi, pi in zip(q, q_prev))

        penalizacion = 0.0
        if limits:
            keys = ['q1','q2','q3','q4']
            for qi, k in zip(q, keys):
                if k in limits:
                    mn, mx = limits[k]
                    span = mx - mn
                    if span > 0:
                        dist = min(qi - mn, mx - qi)
                        threshold = 0.1 * span
                        if dist < threshold:
                            penalizacion += (threshold - dist) / threshold

        puntaje = costo_cambio + 10.0 * penalizacion

        if codo_estandar in ('up', 'down'):
            q2_deg = q[1]
            is_down = (q2_deg >= 0.0)
            matches = (is_down and codo_estandar == 'down') or (not is_down and codo_estandar == 'up')
            elbow_bias = 8.0
            if not matches:
                puntaje += elbow_bias
        if puntaje < mejor_score:
            mejor_score = puntaje
            q_optima = q

    return q_optima

def print_fk(q1, q2, q3, q4):
    x, y, z, phi = fk(q1, q2, q3, q4)
    print(f"FK -> x: {x:.3f} cm, y: {y:.3f} cm, z: {z:.3f} cm, phi: {phi:.3f}°")

def print_ik(x, y, z, phi_deg, q_prev=None, limits=None, codo_estandar=None):
    q = ik(x, y, z, phi_deg, q_prev=q_prev, limits=limits, codo_estandar=codo_estandar)
    if q is None:
        print("IK -> No hay solución válida para la pose dada.")
    else:
        print(f"IK: q1={q[0]:.2f}°, q2={q[1]:.2f}°, q3={q[2]:.2f} cm, q4={q[3]:.2f}°")

def test_ik_fk(q, limits=None, codo_estandar=None):
    x, y, z, phi = fk(*q)
    q_ = ik(x, y, z, phi, q_prev=q, limits=limits, codo_estandar=None)
    iguales = all(abs(a - b) < 1e-3 for a, b in zip(q, q_))
    return q_, iguales

if __name__ == "__main__":
    print(test_ik_fk([45, 45, 2, 90]))