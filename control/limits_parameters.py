import math

# Limites fisicos y de hardware de las articulaciones
LIMITS = {
    'q1': ( -90.0 , 90.0 ),   # Brazo 1 (grados)
    'q2': (-100.0 , 100.0),   # Brazo 2 (grados)
    'q3': (  0.0  ,  4.4 ),   # Cremallera (cm, desplazamiento lineal)
    'q4': ( 0.0  , 180.0 ),   # Rotacion del efector (grados)
}

# Constantes geométricas y parámetros del robot (en cm)
a = 11.512              # Distancia vertical entre S0 y S1
b = 14.46               # Distancia vertical entre S1 y S2
c = 1.3                 # Distancia horizontal entre S1 y S2 (direccion y0)
d = 8                   # Distancia horizontal entre S1 y S2 (direccion x0)
l1 = 10.1               # Longitud efectiva del primer eslabón  
l2 = math.hypot(d,c)    # Longitud efectiva del segundo eslabón
l3 = 14.66              # Longitud efectiva del tercer eslabón
l4 = 8.6                # Longitud del efector