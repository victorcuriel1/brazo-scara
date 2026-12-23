# ============================================================
#   YOLO + ArUco + Clasificación por color/sellado
#   + Grid del sistema de referencia (mm)
#   + Ángulo robusto en el mundo (PCA + coherencia)
#   + Suavizado temporal (historial + mediana)
#   + Servidor TCP:
#       Cliente manda:  "DETECT\n"
#       Servidor responde: "OBJ x y phi tipo\n"
#       (solo para blísteres SELLADOS)
#
#   + ANGULO "NMS" (ventana temporal):
#       elimina picos y devuelve el ángulo dominante real
#       (cluster por bins + mediana)
# ============================================================

import cv2                  # OpenCV: cámara, aruco, dibujado, visión en general
import time                 # tiempos para FPS y buffers
import argparse             # leer parámetros desde terminal
import numpy as np          
from pathlib import Path    
from ultralytics import YOLO 
#import os                   # variables de entorno
#import warnings             # silenciar warnings molestos
import socket               # TCP server para comunicar con otra computadora

# Silencia warnings de librerías (por ejemplo, de ultralytics)
#warnings.filterwarnings('ignore', category=UserWarning)

# Forzamos CPU si hay problemas con CUDA (o si querés siempre CPU)
#os.environ['CUDA_VISIBLE_DEVICES'] = '-1'


# ===================== CONFIG DEL PLANO (mm) =====================
WORLD_WIDTH_MM  = 353.7   #ancho 
WORLD_HEIGHT_MM = 236.2   #alto 

ARUCO_IDS_CORNERS = [1, 0, 3, 4]

# P/ recorte de esquinas 
CROP_SIZE_MM_X = 70.0
CROP_SIZE_MM_Y = 65.0

# ===================== CONFIG TCP (SERVIDOR) =====================
TCP_PORT = 6001   # puerto TCP donde el server escucha

# ===================== ANGULO =====================
ANGLE_WINDOW_SEC = 3.0    # cuántos segundos de ángulos juntamos
ANGLE_BIN_SIZE   = 4.0    # tamaño del bin (grados) para agrupar en clusters
ANGLE_MIN_COUNT  = 10     # mínimo de muestras para aceptar que un cluster es "real"
# ========================================================================


def parse_args():
    """
    Lee argumentos desde consola.
    """
    p = argparse.ArgumentParser()
    p.add_argument("--camera", type=int, default=1)      # índice de cámara 
    p.add_argument("--width", type=int, default=1280)    # ancho del frame
    p.add_argument("--height", type=int, default=720)    # alto del frame
    p.add_argument("--model", type=str, default="auto")  # ruta del .pt 
    p.add_argument("--conf", type=float, default=0.30)   # confianza mínima YOLO
    p.add_argument("--imgsz", type=int, default=640)     # tamaño de entrada YOLO
    return p.parse_args()


def auto_find_weights():
    """
    Busca automáticamente un modelo .pt en el mismo directorio del script.
    Prioriza:
      - best.pt
      - last.pt
    Si no existen, busca en runs/**/weights/
    """
    root = Path(__file__).parent

    # Preferencia: pesos en el mismo folder del script
    prefer = [root / "best.pt", root / "last.pt"]
    for p in prefer:
        if p.exists():
            print(">> Usando pesos:", p)
            return str(p)

    # Si no están ahí, buscamos en runs 
    runs = root / "runs"
    pts = sorted(
        list(runs.glob("**/weights/best.pt")) +
        list(runs.glob("**/weights/last.pt")),
        key=lambda p: p.stat().st_mtime,  # orden por fecha modificación
        reverse=True
    )
    if pts:
        print(">> Usando pesos:", pts[0])
        return str(pts[0])

    # Si no existe ningún .pt, error
    raise FileNotFoundError("No se encontraron pesos .pt")


# ================================================================
#                            ARUCO 
# ================================================================
def get_aruco_detector():
    """
    Crea el detector ArUco:
      - define el diccionario a usar
      - define parámetros del detector
    """
    aruco = cv2.aruco

    # Diccionario ArUco: 4x4 con 50 IDs posibles
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)

    # Parámetros (umbral, refinamiento, etc.)
    params = aruco.DetectorParameters()

    # Detector 
    detector = aruco.ArucoDetector(dictionary, params)
    return detector, dictionary


def compute_homography(frame, detector):
    """
    Calcula homografía H: (pixel u,v) -> (mundo X,Y en mm)

    Pasos:
      1) Detecta los ArUco del frame.
      2) Verifica que estén todos los arucos de las esquinas.
      3) Usa el centro de cada marcador como punto.
      4) Mapea esos puntos imagen a puntos reales del mundo.
      5) cv2.findHomography => matriz H (3x3)

    """
    # Pasamos a escala de grises (mejor para detectar marcadores)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detecta marcadores: corners (list), ids (Nx1)
    corners, ids, _ = detector.detectMarkers(gray)

    # Si no detectó nada, no hay homografía
    if ids is None or len(ids) == 0:
        return None, None

    # ids viene como Nx1, lo pasamos a vector 1xN
    ids = ids.flatten()

    img_pts = []  # se guardan los centros de los piexeles, en el orden marcado

    # Recorremos los IDs en el orden marcado (esquinas)
    for target_id in ARUCO_IDS_CORNERS:
        # Si falta algún ID, no se puede calibrar
        if target_id not in ids:
            return None, (corners, ids)

        # Se busca el índice del marcador target_id dentro del vector ids
        idx = np.where(ids == target_id)[0][0]

        # corners[idx] tiene forma (1,4,2). Se agarra [0] para (4,2)
        c = corners[idx][0]    # 4 esquinas del marcador en pixeles

        # Centro del marcador = promedio de sus 4 esquinas
        cx = np.mean(c[:, 0])
        cy = np.mean(c[:, 1])

        img_pts.append([cx, cy])

    # Convertimos a array float32 para OpenCV
    img_pts = np.array(img_pts, dtype=np.float32)

    # Definimos coordenadas mundo (mm)
    W2 = WORLD_WIDTH_MM / 2.0
    H  = WORLD_HEIGHT_MM

    # Se mapean los IDs en el orden:
    world_pts = np.array([
        [-W2, 0.0],  # id 4 (abajo izquierda)
        [ W2, 0.0],  # id 3 (abajo derecha)
        [ W2,   H],  # id 0 (arriba derecha)
        [-W2,   H],  # id 1 (arriba izquierda)
    ], dtype=np.float32)

    # findHomography calcula H tal que: world = H * imagen (en homogéneas)
    Hmat, _ = cv2.findHomography(img_pts, world_pts, 0)
    return Hmat, (corners, ids)


def project_pixel_to_world(H, x, y):
    """
    Homografía:
      [X Y W]^T = H * [u v 1]^T
      Xmm = X/W , Ymm = Y/W
    """
    pt = np.array([x, y, 1.0], dtype=np.float32)
    dst = H @ pt
    if dst[2] == 0:
        return None
    return float(dst[0] / dst[2]), float(dst[1] / dst[2])


def to_world_vector(H, p1, p2):
    """
    Convierte dos puntos en pixeles a un vector en mundo (mm):
      v = world(p2) - world(p1)
    """
    w1 = project_pixel_to_world(H, p1[0], p1[1])
    w2 = project_pixel_to_world(H, p2[0], p2[1])
    if w1 is None or w2 is None:
        return None
    return np.array([w2[0] - w1[0], w2[1] - w1[1]], dtype=float)


# ================================================================
#        ÁNGULO EN EL PLANO ARUCO USANDO PCA EN MUNDO
# ================================================================
def robust_angle_world(H, bbox, frame):
    """
    Calculamos un ángulo robusto del blister en el mundo (mm).

    Pasos:
      1) Recorta ROI del frame usando bbox (caja delimitadora).
      2) Encuentra contorno del blister (Canny + close).
      3) Proyecta todos los puntos del contorno a mundo (mm).
      4) PCA 2D (cov + eig) => eje principal.
      5) Fuerza coherencia: vector apunta hacia +X.
      6) Devuelve (angulo 0..180, confiable)

    Confiable = el contorno es "alargado" (no redondo), usando ratio de autovalores.
    """

    # bbox viene como xyxy (x1,y1,x2,y2)
    x1, y1, x2, y2 = map(int, bbox)

    # Tamaño del frame
    h, w = frame.shape[:2]

    # Clamp para evitar indices fuera de imagen
    x1c = max(0, x1)
    y1c = max(0, y1)
    x2c = min(w, x2)
    y2c = min(h, y2)

    # ROI del blister
    roi = frame[y1c:y2c, x1c:x2c]
    if roi.size == 0:
        return None, False

    # Preprocesado para edges:
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

    # CLAHE mejora contraste local (ayuda con iluminación)
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8,8))
    gray = clahe.apply(gray)

    # Suavizado para reducir ruido antes de Canny
    gray = cv2.GaussianBlur(gray, (7,7), 0)

    # Canny: detecta bordes
    edges = cv2.Canny(gray, 50, 100)

    # Operación "close" para cerrar huecos en bordes
    kernel = np.ones((5,5), np.uint8)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)

    # Contornos externos en la imagen de bordes
    cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # "Cuanto borde hay"
    edge_ratio = np.count_nonzero(edges) / edges.size
    print("edge ratio:", edge_ratio)

    # Ventanas de debug (OJO: comentar para mejorar rendimiento)
    cv2.imshow("ROI", roi)
    cv2.imshow("Edges (Canny)", edges)

    if not cnts:
        return None, False

    # Se agarra el contorno más grande
    cnt = max(cnts, key=cv2.contourArea).reshape(-1, 2)

    # Dibujamos el contorno sobre ROI (debug)
    cv2.drawContours(roi, [cnt], -1, (0, 255, 0), 2)
    cv2.imshow("ROI + contour", roi)

    # Convertimos contorno a coords globales (se suma el offset del ROI)
    cnt[:, 0] += x1c
    cnt[:, 1] += y1c

    # Proyectamos cada punto del contorno al mundo (mm)
    world_pts = []
    for (px, py) in cnt:
        p_world = project_pixel_to_world(H, float(px), float(py))
        if p_world is not None:
            world_pts.append(p_world)

    # Si hay muy pocos puntos, PCA no es confiable
    if len(world_pts) < 10:
        return None, False

    world_pts = np.array(world_pts, dtype=np.float32)

    # Centramos datos (mover a origen) (PCA siempre se hace con datos centrados)
    mean = np.mean(world_pts, axis=0)
    centered = world_pts - mean

    # Matriz de covarianza 2D
    cov = np.cov(centered.T)

    # Autovalores/autovectores (eigh se usa para matriz simétrica)
    eigvals, eigvecs = np.linalg.eigh(cov)  # eigvals: dispersión en cada eje. eigvecs: dirección de cada eje

    # Índice del autovalor mayor (dirección principal)
    idx_max = np.argmax(eigvals)
    idx_min = 1 - idx_max

    lambda_max = eigvals[idx_max]
    lambda_min = eigvals[idx_min]

    # Si el autovalor mayor es muy pequeño, el contorno no tiene estructura
    if lambda_max <= 1e-6:
        return None, False

    # Ratio de alargamiento:
    #   elong_ratio cercano a 0 => muy alargado (bueno)
    #   elong_ratio cercano a 1 => casi circular (malo)
    elong_ratio = lambda_min / lambda_max

    # Vector principal (autovector del autovalor mayor)
    v = eigvecs[:, idx_max]   # [vx, vy]
    v = v / np.linalg.norm(v)

    # Coherencia: forzamos que el vector apunte hacia +X 
    if v[0] < 0:
        v = -v

    # Ángulo respecto al eje X del mundo
    ang = np.degrees(np.arctan2(v[1], v[0]))  # puede ser negativo
    if ang < 0:
        ang += 180.0  # normalizamos a 0..180

    # Definimos confiabilidad según elong_ratio (umbral empírico)
    is_reliable = elong_ratio < 0.5

    return float(ang), bool(is_reliable)


# ================================================================
#          ANGULO FINAL (cluster dominante + mediana) 
# ================================================================
def angular_nms(angles, bin_size=5.0, min_count=3):
    """
    Clustering por bins:
      - Agrupa ángulos en bins redondeando por bin_size
      - Se queda con el bin (cluster) con más muestras
      - Devuelve la mediana de ese cluster

    Sirve para eliminar picos raros
    """
    if angles is None or len(angles) < min_count:
        return None

    angles = np.array(angles, dtype=float)

    bins = {}
    for a in angles:
        b = round(a / bin_size) * bin_size
        bins.setdefault(b, []).append(float(a))

    # Elegimos el bin con más elementos
    dominant_bin, dominant_list = max(bins.items(), key=lambda kv: len(kv[1]))

    if len(dominant_list) < min_count:
        return None

    # Mediana del cluster dominante
    return float(np.median(dominant_list))


# ================================================================
#                CLASIFICADOR BLISTER (TU LÓGICA)
# ================================================================
def draw_box(img, xyxy, label, color=(0, 255, 0), thickness=2):
    """
    Acá se dibuja::
      - el rectángulo del bbox
      - el fondo del texto
      - y el label de cada blister
    """
    x1, y1, x2, y2 = map(int, xyxy)
    cv2.rectangle(img, (x1, y1), (x2, y2), color, thickness)

    # Medimos tamaño del texto para dibujar un rectángulo de fondo
    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
    cv2.rectangle(img, (x1, y1 - th - 6), (x1 + tw + 6, y1), color, -1)

    # Texto negro sobre fondo de color
    cv2.putText(
        img, label, (x1 + 3, y1 - 4),
        cv2.FONT_HERSHEY_SIMPLEX, 0.5,
        (0, 0, 0), 1, cv2.LINE_AA
    )


def hole_inside_blister(h_box, b_box):
    """
    Determina si un hueco detectado cae dentro de un blister:
      - Toma centro del bbox del hueco
      - Verifica si está dentro del bbox del blister
    """
    hx1, hy1, hx2, hy2 = h_box
    bx1, by1, bx2, by2 = b_box
    cx = (hx1 + hx2) / 2
    cy = (hy1 + hy2) / 2
    return (bx1 <= cx <= bx2) and (by1 <= cy <= by2)


# ================================================================
#                           MAIN
# ================================================================
def main():
    args = parse_args()
    cap = cv2.VideoCapture(args.camera) # Se abre la camara con los parametros de antes
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, 30)

    if not cap.isOpened():
        print("No se pudo abrir la cámara")
        return

    # Se carga el modelo YOLO
    model_path = auto_find_weights() if args.model == "auto" else args.model
    model = YOLO(model_path)

    # Mapa id->nombre de clases (con Ultralytics)
    class_names = model.names # Diccionario que me entrega el YOLO
    print("Clases YOLO:", class_names)

    # Se sacan las IDs de las clases de color y hueco
    color_ids = {}   
    hueco_id = None  

    for cid, name in class_names.items():
        n = name.lower() #para no tener problemas con mayusculas/minusculas
        if "azul" in n:
            color_ids["Azul"] = cid
        elif "negro" in n:
            color_ids["Negro"] = cid
        elif "rojo" in n:
            color_ids["Rojo"] = cid
        elif "verde" in n:
            color_ids["Verde"] = cid
        elif "hueco" in n or "hole" in n or "agujero" in n:
            hueco_id = cid

    # Fallback si no encontró por nombres 
    #if not color_ids:
     #   color_ids = {"Azul": 0, "Negro": 1, "Rojo": 2, "Verde": 3}
      #  print("No se encontraron las clases de los blisters")

    #if hueco_id is None:
     #   hueco_id = 4
      #  print("⚠️ No encontré clase 'hueco', asumo id=4")

    print(f"Colores detectados: {color_ids}")
    print(f"ID de hueco: {hueco_id}")

    # ArUco / homografía 
    detector, dictionary = get_aruco_detector()
    H = None            # matriz homografía (pixel->mundo)
    H_ok = False        # si ya tenemos homografía válida
    force_recalib = False  # P/ recalibrar al tocar 'c'

    prev = time.time()  # p/ FPS

    # Suavizados / historiales
    angle_history = {}      # klista corta de angulos recientes
    center_smooth = {}      # centro suavizado por blister
    MAX_HISTORY = 7         # cantidad máxima para mediana
    ALPHA_CENTER = 0.30     # peso del dato nuevo en suavizado EMA

    # Buffer temporal para calculo del angulo robusto
    angle_time_buffer = {}

    # Servidor TCP (no bloqueante, no para si no hay cliente)
    server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM) # Se crea el canal de comunicacion TCP

    # REUSEADDR: para reutilizar el puerto al reiniciar
    server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

    # "" = todas las interfaces (PC como servidor accesible por LAN)
    server_sock.bind(("", TCP_PORT))
    server_sock.listen(1)          # colocamos maximo 1 cliente
    server_sock.setblocking(False) # modo no bloqueante para no frenar la visión
    print(f"Servidor TCP escuchando en puerto: {TCP_PORT}")

    client_sock = None
    client_addr = None
    recv_buffer = b""              # acumulador de bytes recibidos

    # -------- LOOP PRINCIPAL --------
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # ------------------- ARUCO (recalibración manual) -------------------
        ar_data = None

        if force_recalib:
            # Recalibramos solo si se presiona c
            H_new, ar_data = compute_homography(frame, detector)

            if H_new is not None:
                H = H_new
                H_ok = True
                print(">> Calibración exitosa.")
            else:
                print(">> No se encontraron los 4 ArUco. Se mantiene calibración previa.")

            # Se recalibra solo una vez (hasta volver a tocar 'c')
            force_recalib = False

        else:
            # Si no recalibramos, solo dibujamos los ArUco si aparecen y no se recalcula la homografía
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)

            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        # Se dibuja el rectangulo del plano si hay homografía válida
        if H_ok:
            W2 = WORLD_WIDTH_MM / 2.0
            Hh = WORLD_HEIGHT_MM

            # Esquinas mundo (nuestro rectangulo marcado por los arucos)
            world_corners = np.array([
                [-W2, 0.0],
                [ W2, 0.0],
                [ W2, Hh ],
                [-W2, Hh ],
            ], dtype=np.float32)

            # Inversa: mundo -> imagen (para dibujar la forma del rectángulo)
            H_inv = np.linalg.inv(H)

            img_corners = []
            for X, Y in world_corners:
                pt_world = np.array([X, Y, 1.0], dtype=np.float32)
                dst = H_inv @ pt_world
                u, v = dst[0]/dst[2], dst[1]/dst[2]
                img_corners.append([int(u), int(v)])
            img_corners = np.array(img_corners, dtype=np.int32) # lista de 4 puntos (x,y) en pixeles

            # Dibujamos las 4 líneas del rectángulo
            for i in range(4):
                x1, y1 = img_corners[i]
                x2, y2 = img_corners[(i+1)%4]
                cv2.line(frame, (x1,y1), (x2, y2), (0,255,0),2)

        # ------------------- YOLO -------------------
        # Se ejecuta YOLO sobre el frame completo
        res = model(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]

        # Extrae bboxes y clases (si hay detecciones)
        boxes = res.boxes.xyxy.cpu().numpy() if res.boxes is not None else []
        cls_ids = res.boxes.cls.cpu().numpy().astype(int) if res.boxes is not None else []

        # Separamos detecciones "huecos" y "blisters por color"
        huecos = []
        blisters_por_color = {k: [] for k in color_ids.keys()}

        for xyxy, cid in zip(boxes, cls_ids):
            if cid == hueco_id:
                huecos.append(xyxy)
            else:
                for color, color_id in color_ids.items():
                    if cid == color_id:
                        blisters_por_color[color].append(xyxy)
                        break

        # SOLO guardamos info TCP del "mejor" blister SELLADO
        best_target = None   
        best_key = None
        best_ang_nms = None

        # -------- CLASIFICAR + COORDENADAS + ÁNGULO  --------
        for color, blisters in blisters_por_color.items():
            for idx, b_box in enumerate(blisters):
                bx1, by1, bx2, by2 = b_box

                # key identifica a ese blister dentro de este frame (por color + idx
                key = f"{color}_{idx}"

                # Centro del bbox (pixel)
                cx_raw = (bx1 + bx2) / 2.0
                cy_raw = (by1 + by2) / 2.0

                # Suavizado de centro 
                if key not in center_smooth:
                    center_smooth[key] = (cx_raw, cy_raw)

                prev_cx, prev_cy = center_smooth[key]
                cx = ALPHA_CENTER * cx_raw + (1 - ALPHA_CENTER) * prev_cx
                cy = ALPHA_CENTER * cy_raw + (1 - ALPHA_CENTER) * prev_cy
                center_smooth[key] = (cx, cy)

                # Filtro por área permitida 
                # Si tenemos homografía, descartamos fuera de:
                #   - rectángulo mundo
                #   - esquinas recortadas inferiores
                if H_ok:
                    world = project_pixel_to_world(H, cx, cy)
                    if world is not None:
                        Xmm, Ymm = world

                        # Condición: recortar fuera del rectángulo mundo
                        outside_rect = (
                            Xmm < -WORLD_WIDTH_MM / 2.0 or Xmm > WORLD_WIDTH_MM / 2.0 or
                            Ymm < 0 or Ymm > WORLD_HEIGHT_MM
                        )

                        # Condición: recortar esquina inferior izquierda
                        in_crop_left = (
                            Xmm < -WORLD_WIDTH_MM / 2.0 + CROP_SIZE_MM_X and
                            Ymm < CROP_SIZE_MM_Y
                        )

                        # Condición: recortar esquina inferior derecha
                        in_crop_right = (
                            Xmm > WORLD_WIDTH_MM / 2.0 - CROP_SIZE_MM_X and
                            Ymm < CROP_SIZE_MM_Y
                        )

                        if outside_rect or in_crop_left or in_crop_right:
                            continue  # ignoramos el blister
                    else:
                        continue  # no se pudo proyectar => ignoramos

                # Centro int para dibujar
                cx_i, cy_i = int(cx), int(cy)

                # -------- Determinar si es sellado o no --------
                # La condición es que tiene un hueco si 
                # existe un bbox hueco dentro del bbox del blister
                tiene_hueco = any(hole_inside_blister(h, b_box) for h in huecos)

                if tiene_hueco:
                    estado = "NO Sellado"
                    color_bgr = (0, 0, 255)   #rojo
                else:
                    estado = "Sellado"
                    color_bgr = (0, 255, 0)   #verde

                # Se dibuja bbox y estado de sellado o no sellado
                label = f"Blister {color} - {estado}"
                draw_box(frame, b_box, label, color=color_bgr)

                # Se procesa ángulo y centro solo para SELLADOS y con homografía OK 
                if (not tiene_hueco) and H_ok:
                    # Ángulo robusto 
                    ang_raw, is_reliable = robust_angle_world(H, b_box, frame)

                    # Si no pudo calcular ángulo se intenta usar el último histórico
                    if ang_raw is None:
                        if key in angle_history and angle_history[key]:
                            ang_final = angle_history[key][-1]
                        else:
                            continue
                    else:
                        # Inicializar historial si no existe
                        if key not in angle_history:
                            angle_history[key] = [ang_raw]
                        else:
                            prev_ang = angle_history[key][-1]

                            # Corrección de wrap-around:
                            # Si hay salto grande se ajusta +-180 para mantener continuidad
                            diff = ang_raw - prev_ang
                            if diff > 90.0:
                                ang_raw -= 180.0
                            elif diff < -90.0:
                                ang_raw += 180.0

                            # Normalizamos a [0,180)
                            while ang_raw < 0.0:
                                ang_raw += 180.0
                            while ang_raw >= 180.0:
                                ang_raw -= 180.0

                            # Si no es confiable, congelamos usando el ángulo anterior
                            if not is_reliable:
                                ang_use = prev_ang
                            else:
                                ang_use = ang_raw

                            # Guardar en historial 
                            angle_history[key].append(ang_use)
                            if len(angle_history[key]) > MAX_HISTORY:
                                angle_history[key].pop(0)

                        # Ángulo “final” por mediana de la historia corta (quita picos)
                        ang_final = float(np.median(angle_history[key]))

                    # ================== ANGULO NMS (ventana temporal) ==================
                    now_t = time.time()

                    if key not in angle_time_buffer:
                        angle_time_buffer[key] = []

                    # Guardar (tiempo, ángulo)
                    angle_time_buffer[key].append((now_t, ang_final))

                    # Limpiar muestras que ya pasaron la ventana temporal
                    angle_time_buffer[key] = [
                        (t, a) for (t, a) in angle_time_buffer[key]
                        if (now_t - t) <= ANGLE_WINDOW_SEC
                    ]

                    # Sacamos sólo la lista de ángulos de la ventana
                    angles_window = [a for (_, a) in angle_time_buffer[key]]

                    # Clustering por bins + mediana del cluster dominante
                    ang_nms = angular_nms(
                        angles_window,
                        bin_size=ANGLE_BIN_SIZE,
                        min_count=ANGLE_MIN_COUNT
                    )

                    # Si aún no hay suficientes datos, usamos ang_final
                    if ang_nms is None:
                        ang_nms = ang_final
                    # ==========================================================

                    # ---- Centro en mm (mundo) ----
                    world = project_pixel_to_world(H, cx, cy)
                    if world is not None:
                        Xmm, Ymm = world

                        # Dibujar centro + texto con coordenadas y ángulo (usa ang_final)
                        text = f"{Xmm:.1f}mm {Ymm:.1f}mm {ang_final:.1f}°"
                        cv2.circle(frame, (cx_i, cy_i), 4, color_bgr, -1)
                        cv2.putText(frame, text, (cx_i+10, cy_i),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color_bgr, 2)

                        # Elegimos best_target por mayor área de bbox
                        area = (bx2 - bx1) * (by2 - by1)
                        if best_target is None or area > best_target["area"]:
                            best_target = {
                                "Xmm": Xmm,
                                "Ymm": Ymm,
                                "ang": best_ang_nms,  
                                "color": color,
                                "area": area
                            }
                            best_key = key
                            best_ang_nms = ang_nms

                # Si es NO Sellado: no mostramos centro ni lo usamos para TCP

        # =============== mostrar ANG FINAL del best_target ===============
        if best_target is not None and best_ang_nms is not None:
            cv2.putText(frame, f"ANG FINAL (ventana): {best_ang_nms:.1f} deg",
                        (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
        else:
            cv2.putText(frame, "ANG FINAL (ventana): NONE",
                        (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
            

        # ================== TCP SERVER LOOP (no bloqueante) ==================
        # Manejo no bloqueante:
        #   - si no hay cliente, intentamos accept()
        #   - si hay cliente, intentamos recv()
        #   - acumulamos en recv_buffer hasta encontrar "\n"
        if client_sock is None:
            try:
                client_sock, client_addr = server_sock.accept()
                client_sock.setblocking(False)
                recv_buffer = b""
                print(f">> Cliente conectado desde {client_addr}")
            except BlockingIOError:
                pass
        else:
            try:
                data = client_sock.recv(1024)
                if data:
                    recv_buffer += data

                    # Procesar comandos por línea 
                    while b"\n" in recv_buffer:
                        line, recv_buffer = recv_buffer.split(b"\n", 1)
                        cmd = line.strip().upper()

                        # Protocolo: el cliente manda "DETECT"
                        if cmd == b"DETECT":
                            # Respondemos sólo con los valores de SELLADO (best_target)
                            if best_target is not None:
                                msg = "OBJ {:.2f} {:.2f} {:.2f} {}\n".format(
                                    best_target["Ymm"],
                                    best_target["Xmm"],
                                    best_target["ang"],
                                    best_target["color"]
                                )
                            else:
                                msg = "OBJ 0.00 0.00 0.00 NONE\n"

                            # Intento de envío
                            try:
                                client_sock.sendall(msg.encode("ascii"))
                            except Exception as e:
                                print("Error enviando al cliente:", e)
                                client_sock.close()
                                client_sock = None
                                client_addr = None
                                recv_buffer = b""

                else:
                    # recv() devolvió b"" => cliente cerró conexión
                    print("Cliente desconectado")
                    client_sock.close()
                    client_sock = None
                    client_addr = None
                    recv_buffer = b""

            except BlockingIOError:
                # No había data para leer en este frame 
                pass
            except ConnectionResetError:
                # Cliente cortó de golpe
                print("Cliente reseteó la conexión")
                client_sock.close()
                client_sock = None
                client_addr = None
                recv_buffer = b""

        # ---- FPS ----
        now = time.time()
        fps = 1.0 / (now - prev)
        prev = now
        cv2.putText(frame, f"FPS: {fps:.1f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        # Mostrar ventana principal
        cv2.imshow("DETECCIÓN DE BLISTERS", frame)

        # Teclas
        k = cv2.waitKey(1) & 0xFF
        if k == 27 or k == ord('q'):  # ESC o q => salir
            break

        if k == ord('c'):
            # Recalibra homografía (una sola vez) en el próximo frame
            print(">> Recalibrando plano...")
            force_recalib = True

    # Cleanup 
    cap.release()
    if client_sock is not None:
        client_sock.close()
    server_sock.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

