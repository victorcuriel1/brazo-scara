import socket

CAM_IP = "192.168.135.54"   # IP de la PC con el sistema de visión
CAM_PORT = 6001             # Puerto del servidor de visión

def get_object_localization():
    # Habla con la PC de la cámara por TCP:
    #  - manda: 'DETECT\n'
    #  - recibe: 'OBJ x y phi tipo\n'
    # Retorna:
    #   (x, y, phi, tipo) | None              

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        sock.connect((CAM_IP, CAM_PORT))
    except Exception as e:
        print(f"No se pudo conectar con la cámara en {CAM_IP}:{CAM_PORT}: {e}")
        return None

    try:
        # Envio
        sock.sendall(b"DETECT\n")

        # Lectura
        buf = b""
        while b"\n" not in buf:
            received = sock.recv(64)
            if not received:
                return None
            buf += received

        line = buf.decode("ascii").strip()
        parts = line.split()

        if len(parts) != 5 or parts[0] != "OBJ":
            print(f"Respuesta de cámara inválida: '{line}'")
            return None

        x   = float(parts[1])/10
        y   = float(parts[2])/10
        phi = float(parts[3])
        tipo = parts[4]

        return (x, y, phi, tipo)

    finally:
        sock.close()
