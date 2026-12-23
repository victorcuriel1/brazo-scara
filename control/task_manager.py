from kinematics import fk, ik
from comms import RobotComm
from limits_parameters import LIMITS, a, b, l3, l4
import time

class RobotAction:
    SAFE_Z = 2.5
    GRAB_Z = -0.9
    DROP_Z = 0.7

    SAFE_Q3 = a + b - l4 - l3 - SAFE_Z
    GRAB_Q3 = a + b - l4 - l3 - GRAB_Z

    def __init__(self, comm=None):
        self.comm = comm or RobotComm()

    def move_to(self, target, phi=None, print_q=False, q4_zero=False):
    # Mueve el extremo a una localización cartesiana (x, y, z, phi) o articular (q list).
        # Si target es lista de 4 y phi es None
        # ARTICULAR
        if isinstance(target, (list, tuple)) and len(target) == 4 and phi is None:
            q_target = list(target)
            if q4_zero:
                q_target[3] = 0.0
            self.comm.send_joint_command(q_target)
            time.sleep(2)
            return
        
        # Si target es lista de 3 (x, y, z) o 4
        # CARTESIANO
        if isinstance(target, (list, tuple)) and (len(target) == 3 or (len(target) == 4 and phi is not None)):
            x, y, z = target[:3]
            phi_val = phi if phi is not None else (target[3] if len(target) == 4 else 0.0)
            q_act = self.comm.request_state()
            codo_estandar = 'down' if q_act[1] >= 0.0 else 'up'
            q_target = ik(x, y, z, phi_val, q_prev=q_act, limits=LIMITS, codo_estandar=codo_estandar)
            if q_target is None:
                raise ValueError(f"Pose no alcanzable: ({x}, {y}, {z}, {phi_val})")
            q_target = list(q_target)
            if q4_zero:
                q_target[3] = 0
    
        if print_q:
            return q_target
        self.comm.send_joint_command(q_target)
        time.sleep(2)
        return

    def go_home(self):
        self.comm.home()
        time.sleep(2)

    def search(self):
        self.comm._send_line("SEARCH")
        time.sleep(2)

    def pick(self, x, y):
    # Realiza la secuencia de pick
    # 1. Moverse sobre el objeto
    # 2. Bajar al nivel de agarre
    # 3. Activar la bomba de vacío
    # 4. Subir a posición segura
        self.move_to([x, y, self.SAFE_Z], phi=0.0, q4_zero=True)
        time.sleep(1) # tarda el servo en moverse
        self.move_to([x, y, self.GRAB_Z], phi=0.0, q4_zero=True)
        self.move_to([x, y, self.GRAB_Z], phi=0.0, q4_zero=True)
        self.comm.pump(True)
        time.sleep(1)
        self.move_to([x, y, self.SAFE_Z], phi=0.0, q4_zero=True)

    def place(self, q1, q2, q3, phi):
        # Realiza la secuencia de place
        # 1. Moverse sobre la posición de clasificación
        # 2. Bajar al nivel de colocación
        # 3. Desactivar la bomba de vacío
        # 4. Subir a posición segura

        x, y, z, _ = fk(q1, q2, q3, 0)
        ik_result = ik(x, y, z, phi, q_prev=[q1, q2, q3, 0], limits=None, codo_estandar=None)
        if ik_result is None or len(ik_result) != 4:
            raise ValueError("IK no encontró una solución válida para el place.")
        _, _, _, q4 = ik_result
        
        try:
            self.move_to([q1, q2, self.SAFE_Q3, q4])
            time.sleep(1.5) # tarda el servo en moverse
            self.move_to([q1, q2, self.SAFE_Q3, q4])
            self.move_to([q1, q2, q3, q4])
            time.sleep(0.1)
            self.comm.pump(False)
            time.sleep(0.5)
            self.move_to([q1, q2, self.SAFE_Q3, 0.0])
            time.sleep(1) # tarda el servo en moverse
        finally:
            self.comm.pump(False)