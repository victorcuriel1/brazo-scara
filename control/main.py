from comms import RobotComm
from kinematics import ik, fk
from task_manager import RobotAction
from vision_client import get_object_localization
from limits_parameters import LIMITS
from cinta import CintaTransportadora
from workspace import is_inside_workspace
from clasificador import Clasificador
import time
import threading
import msvcrt

comm: RobotComm | None = None
robot: RobotAction | None = None

cancel_pick_place = False

def verificar_camara_o_cinta():
    print("\n[CAMARA] Pidiendo detección...")
    robot.search()
    try:
        coord = get_object_localization()
    except Exception as e:
        print("[CAMARA] No se pudo conectar con la cámara.")
        return
    if coord is None:
        print("[CAMARA] No se recibió nada válido de la cámara.")
        return
    x, y, phi, tipo = coord
    print(f"[CAMARA] Coordenadas recibidas: [{x:.2f}, {y:.2f}, {phi:.2f}] y tipo: {tipo}")
    robot.go_home()
    simular = input("[CINTA] ¿Simular cinta? (s/n): ").strip().lower()
    if simular == 's':
        print("[CINTA] Avanzando cinta")
        cinta.forward()
        time.sleep(2)
        cinta.stop()
        print("[CINTA] Cinta frenada.")

def verificar_cinematica():
    print("[CINEMATICA] ¿Desea probar FK, IK o con valores de la camara (CAM)?")
    opcion = input("-> ").strip().lower()

    if opcion == "fk":
        try:
            q1 = float(input("q1 [°]: "))
            q2 = float(input("q2 [°]: "))
            q3 = float(input("q3 [cm]: "))
            q4 = float(input("q4 [°]: "))
        except ValueError:
            print("[CINEMATICA] Entrada inválida.")
            return
        x, y, z, phi = fk(q1, q2, q3, q4)
        print(f"\nFK(q) -> x={x:.2f} cm, y={y:.2f} cm, z={z:.2f} cm, phi={phi:.2f}°")

    elif opcion == "ik":
        try:
            x   = float(input("x [cm]: "))
            y   = float(input("y [cm]: "))
            z   = float(input("z [cm]: "))
            phi = float(input("phi [°]: "))
        except ValueError:
            print("[CINEMATICA] Entrada inválida.")
            return
        q_prev = comm.request_state() if comm is not None else [0.0, 0.0, 0.0, 0.0]
        q_sol = ik(x, y, z, phi, q_prev=q_prev, limits=LIMITS, codo_estandar=None)
        if q_sol is None:
            print("[CINEMATICA] Localizacion inalcanzable según IK.")
        else:
            q1, q2, q3, q4 = q_sol
            print(f"\nIK(x,y,z,phi) -> q1={q1:.2f}°, q2={q2:.2f}°, q3={q3:.2f} cm, q4={q4:.2f}°")

    elif opcion == "cam":
        try:
            coord = get_object_localization()
            if coord is None:
                print("No se recibió nada válido de la cámara.")
                return
            x, y, phi, tipo = coord
            z = 0.0
            print(f"Valores recibidos de la cámara: x={x:.2f}, y={y:.2f}, phi={phi:.2f}, tipo={tipo}")
        except Exception as e:
            print(f"❌📷 Error al conectar con la cámara: {e}")
            return
        q_prev = comm.request_state() if comm is not None else [0.0, 0.0, 0.0, 0.0]
        q_sol = ik(x, y, z, phi, q_prev=q_prev, limits=LIMITS, codo_estandar=None)
        if q_sol is None:
            print("[CINEMATICA] Localizacion inalcanzable según IK.")
        else:
            q1, q2, q3, q4 = q_sol
            print(f"\nIK(x,y,z,phi) -> q1={q1:.2f}°, q2={q2:.2f}°, q3={q3:.2f} cm, q4={q4:.2f}°")

def pick_and_place(comm: RobotComm):
    global cancel_pick_place
    cancel_pick_place = False
    cont_ciclos = 0

    def check_cancel():
        global cancel_pick_place
        while True:
            if msvcrt.kbhit():
                key = msvcrt.getch()
                if key == b'\r':  # Enter
                    cancel_pick_place = True
                    print("\n[INFO] Cancelación solicitada. Se detendrá al terminar el ciclo actual.")
                    break
            time.sleep(0.05)

    cancel_thread = threading.Thread(target=check_cancel, daemon=True)
    cancel_thread.start()

    print("[INFO] Pick & Place en marcha. Presiona ENTER para cancelar al final del ciclo.")

    while True:
        robot.search()

        if cancel_pick_place:
            print("\n[INFO] Pick & Place cancelado. Volviendo al menú principal...")
            Clasificador.reset()
            robot.go_home()
            return

        try:
            cinta.forward()
            while True:
                if cancel_pick_place:
                    break

                coord = get_object_localization()
                if coord is not None:
                    print("Muestreo cada 10 segundos")
                    for i in range(1, 11):
                        if cancel_pick_place:
                            break
                        print(f"{i} [seg]")
                        time.sleep(1)

                coord = get_object_localization()
                x, y, phi, tipo = coord
                if coord != (0.0, 0.0, 0.0, 'NONE') and is_inside_workspace(x, y):
                    break
                elif coord != (0.0, 0.0, 0.0, 'NONE') and not is_inside_workspace(x, y):
                    print("[PICK & PLACE] Objeto fuera del área de trabajo....")

            cinta.stop()
            if cancel_pick_place:
                print("\n[INFO] Cancelación solicitada durante búsqueda. Volviendo al menú...")
                Clasificador.reset()
                robot.go_home()
                return
            time.sleep(0.5)
            coord = get_object_localization()
            x, y, phi, tipo = coord

            print("➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖")
            print(f"Objeto detectado en P = ({x:.2f}, {y:.2f}, {phi:.2f}) [cm, cm, °]")
            print(f"Tipo detectado: {tipo}")
            print("➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖")

            q_sol = robot.move_to([x, y, 0.0], phi=phi, print_q=True)
            if q_sol is None:
                print("[PICK & PLACE] Localización inalcanzable. Reintentando...")
                robot.go_home()
                continue

            print(f"Solución IK para esa localizacion: {q_sol}")
            robot.pick(x, y)
            print("➡️  REALIZANDO PICK")
            time.sleep(0.5)
            q_pick = comm.request_state()
            print(f"Posiciones articulares alcanzadas: {q_pick}")
            xyz_pick = fk(*q_pick)
            xyz_fmt = tuple(float(f"{float(val):.2f}") for val in xyz_pick)
            print("➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖")
            print(f"Solucion FK del efector con articulaciones actuales: {xyz_fmt}")

            print(f"➡️  REALIZANDO PLACE EN UBICACION PARA BLISTER {tipo}")
            q1_place, q2_place, q3_place = Clasificador.elegir_place(tipo)
            robot.place(q1_place, q2_place, q3_place, phi)
            q_place = comm.request_state()
            print(f"Place numero {Clasificador.contadores[tipo]} del tipo {tipo} realizado en {q_place}.")
            cont_ciclos += 1
            print(f"➡️  CICLO {cont_ciclos} TERMINADO")
            print("➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖➖")

            if cancel_pick_place:
                print("\n[INFO] Cancelación aplicada después del ciclo. Volviendo al menú...")
                Clasificador.reset()
                robot.go_home()
                return

        except Exception as Tecla_de_emergencia:
            print(f"[ERROR] Falló el ciclo: {Tecla_de_emergencia}")
            Clasificador.reset()
            if cancel_pick_place:
                print("\n[INFO] Cancelación solicitada. Volviendo al menú principal...")
                robot.go_home()
                return

            time.sleep(0.5)
            continue

def main():
    global comm, robot, cinta
    comm = RobotComm()
    comm.connect()

    cinta = CintaTransportadora()
    cinta.connect()

    robot = RobotAction(comm)

    print("⚠️  Ctrl + C = parada de emergencia ⚠️")

    try:
        while True:
            print("\n🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪")
            print("🟪    🐧 SELECCIONE UNA OPCION🐧    🟪")
            print("🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪")
            print("🟪 1️⃣  Consultar espacio articular   🟪")
            print("🟪 2️⃣  Verificar cinemática          🟪")
            print("🟪 3️⃣  Verificar cámara y/o cinta    🟪")
            print("🟪 4️⃣  Comenzar Pick & Place         🟪")
            print("🟪 5️⃣  Salir                         🟪")
            print("🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪🟪\n")

            opcion = input("▶️  ").strip()

            if opcion == "1":
                if comm is None:
                    print("❌🤖 Sin conexión al robot.")
                else:
                    q = comm.request_state()
                    print(
                        f"\nEstado actual de las articulaciones:\n"
                        f"q1 = {q[0]:.2f}°\n"
                        f"q2 = {q[1]:.2f}°\n"
                        f"q3 = {q[2]:.2f} cm\n"
                        f"q4 = {q[3]:.2f}°"
                    )
            elif opcion == "2":
                verificar_cinematica()
            elif opcion == "3":
                verificar_camara_o_cinta()
            elif opcion == "4":
                if comm is None:
                    print("❌🤖 Sin conexión al robot.")
                else:
                    print("\n🐧🤖 JF XV INICIADO 🤖🐧")
                    pick_and_place(comm)
            elif opcion == "5":
                print("Saliendo....🔚")
                break
            else:
                print("\n[ERROR] Opción no válida.\n")
    finally:
        if comm is not None:
            comm.close()
            print("\n❌🛜  Conexión con el ESP32 cerrada.")
        if cinta is not None:
            cinta.stop()
            cinta.close()
            print("Detección y conexión con la cinta transportadora cerrada.")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n🚨 Forzando detención del sistema 🚨")
        try:
            if comm is not None:
                comm.stop()
                comm.pump(False)
                comm.close()
            if cinta is not None:
                cinta.stop()
                cinta.close()
        except Exception:
            pass
        print("🚫 Sistema detenido.")