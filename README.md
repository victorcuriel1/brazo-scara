# Robot SCARA con visión artificial

> Robot SCARA de 4 grados de libertad que detecta, clasifica y separa blísteres farmacéuticos sobre una cinta transportadora.

| Materia o contexto | Año | Equipo | Plataforma |
|---|---|---|---|
| Robótica I | 2025 | 4 personas | ESP32 + PC con Python |

<p align="center">
  <img src="docs/images/robot-scara.jpg" alt="Robot SCARA sobre la cinta transportadora" width="460">
</p>

## Descripción

El sistema identifica blísteres por color, determina si están sellados y calcula su posición y orientación en milímetros. Con esos datos, el robot resuelve la cinemática inversa, recoge el producto con una ventosa de vacío y lo deposita en el lugar asignado a su tipo.

El proyecto integra tres módulos: el firmware de control en el ESP32, el control cinemático en Python y el sistema de visión artificial.

## Características principales

- Detección con YOLOv8 de cuatro colores de blíster y de los huecos que indican que un producto está abierto.
- Conversión de píxeles a milímetros mediante homografía con cuatro marcadores ArUco.
- Estimación de la orientación con PCA y filtrado temporal.
- Cinemática directa e inversa propias, con selección de la solución según límites articulares y menor desplazamiento.
- Control PID discreto de dos motores DC con encoder, con anti-windup y desaceleración cerca del objetivo.
- Ciclo automático de recogida y colocación sincronizado con la cinta transportadora.

## Arquitectura

```mermaid
flowchart LR
    CAM[Cámara] --> VIS[Visión: YOLOv8 + ArUco]
    VIS -->|TCP 6001: x, y, ángulo, tipo| CTRL[Control cinemático en Python]
    CTRL -->|TCP 5000: q1, q2, q3, q4| ESP[ESP32: PID y servos]
    CTRL -->|Serial| CINTA[Cinta transportadora]
    ESP --> ROB[Robot SCARA y ventosa]
```

| Articulación | Movimiento | Actuador | Rango |
|---|---|---|---|
| q1 | Rotación del brazo 1 | Motor DC con encoder | -90° a 90° |
| q2 | Rotación del brazo 2 | Motor DC con encoder | -100° a 100° |
| q3 | Desplazamiento vertical | Servo con cremallera | 0 a 4,4 cm |
| q4 | Rotación del efector | Servo | 0° a 180° |

## Tecnologías

| Área | Herramientas |
|---|---|
| Firmware | C++, Arduino, PlatformIO, ESP32Servo |
| Control | Python, NumPy, Matplotlib, PySerial, sockets TCP |
| Visión | YOLOv8 (Ultralytics), OpenCV, ArUco |
| Hardware | ESP32, motores DC con encoder, servos, bomba de vacío, cinta transportadora |

## Estructura del repositorio

```text
brazo-scara/
├── firmware/               Control de actuadores (ESP32, PlatformIO)
│   ├── src/main.cpp
│   ├── platformio.ini
│   └── README.md
├── control/                Cinemática, tareas y comunicación (Python)
│   ├── main.py             Menú principal y ciclo de trabajo
│   ├── kinematics.py       Cinemática directa e inversa
│   ├── task_manager.py     Secuencias de recogida y colocación
│   ├── clasificador.py     Destino según el tipo de blíster
│   ├── comms.py            Comunicación TCP con el ESP32
│   ├── vision_client.py    Cliente del sistema de visión
│   ├── cinta.py            Control de la cinta transportadora
│   ├── workspace.py        Cálculo del área de trabajo
│   ├── limits_parameters.py
│   └── README.md
├── vision/                 Detección y localización (Python)
│   ├── VisionFinal.py
│   ├── best.pt             Modelo entrenado
│   ├── training/           Resultados del entrenamiento
│   └── README.md
└── docs/images/
```

## Puesta en marcha

1. **Firmware:** completar `ssid` y `password` en `firmware/src/main.cpp` y cargarlo al ESP32 con PlatformIO.
2. **Visión:** colocar los marcadores ArUco, iniciar el sistema y presionar `c` para calibrar.

   ```bash
   cd vision
   pip install -r requirements.txt
   python VisionFinal.py --camera 0
   ```

3. **Control:** ajustar las direcciones IP en `comms.py` y `vision_client.py`, y el puerto de la cinta en `cinta.py`.

   ```bash
   cd control
   pip install -r requirements.txt
   python main.py
   ```

El módulo de control se ejecuta en Windows. Cada carpeta incluye un README con su configuración detallada.

## Resultados

El sistema alcanzó un **90 % de precisión** en la detección de productos defectuosos, medido en pruebas con el robot en funcionamiento.

<p align="center">
  <img src="docs/images/deteccion-blisters.jpg" alt="Detección de blísteres y huecos con YOLOv8" width="400">
  <img src="docs/images/workspace-xy.png" alt="Área de trabajo del robot en el plano XY" width="400">
</p>

El modelo se entrenó con un dataset propio, etiquetado en cinco clases: Azul, Negro, Rojo, Verde y Hueco.

## Documentación

- [Firmware del ESP32](firmware/README.md)
- [Control cinemático](control/README.md)
- [Visión artificial](vision/README.md)

## Autores

- Victor Gabriel Curiel Gonzalez
- Judith Giselle Jacquet Boschi
- Fabrizzio Sebastian Bianchini Morel
- Ximena Lujan Quenhan Riveros

Ingeniería Mecatrónica, Facultad de Ingeniería, Universidad Nacional de Asunción (FIUNA).

## Licencia

Distribuido bajo la licencia [MIT](LICENSE).
