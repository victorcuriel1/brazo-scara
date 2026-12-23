from kinematics import fk
from limits_parameters import a, b, l3, l4

class Clasificador:
    def __init__(self):
        self.contadores = {'Rojo': 0, 'Azul': 0, 'Verde': 0}
        self.lugares = {    # (q1, q2, z_base) para cada tipo
            'Rojo':  (-90.0, 0.0, 0.3),
            'Azul':  (-30.0, -105.0, 0.5),
            'Verde': (90.0, 0.0, 0.5)
        }
        self.altura_objeto = 1.6  # altura de cada blister [cm]

    def elegir_place(self, tipo):
        q1, q2, z_base = self.lugares[tipo]
        n = self.contadores[tipo]
        if n >= 2:
            return q1, q2, 0.49
        else:
            z = z_base + n * self.altura_objeto
            self.contadores[tipo] += 1
        q3 = a + b - l4 - l3 - z
        if q3 < 0.49:
            q3 = 0.49
        return q1, q2, q3

    def reset(self):
        for k in self.contadores:
            self.contadores[k] = 0

Clasificador = Clasificador()