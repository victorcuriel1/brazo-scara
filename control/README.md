# Control cinemático del robot SCARA

> Cinemática, secuencias de trabajo y comunicación entre módulos. Parte del proyecto [Robot SCARA con visión artificial](../README.md).

## Módulos

| Archivo | Función |
|---|---|
| `main.py` | Menú principal y ciclo de recogida y colocación |
| `kinematics.py` | Cinemática directa e inversa por parámetros DH |
| `task_manager.py` | Secuencias de movimiento, recogida y colocación |
| `clasificador.py` | Posición de destino y apilado según el tipo de blíster |
| `comms.py` | Comunicación TCP con el ESP32 |
| `vision_client.py` | Cliente TCP del sistema de visión |
| `cinta.py` | Control por puerto serie de la cinta transportadora |
| `limits_parameters.py` | Límites articulares y dimensiones del robot |
| `workspace.py` | Cálculo y verificación del área de trabajo |

## Configuración

| Parámetro | Archivo | Descripción |
|---|---|---|
| `ESP_IP` | `comms.py` | IP del ESP32 |
| `CAM_IP` | `vision_client.py` | IP de la PC con el sistema de visión |
| `ARDUINO_PORT` | `cinta.py` | Puerto serie de la cinta |

## Uso

```bash
pip install -r requirements.txt
python main.py
```

El programa requiere Windows, porque utiliza `msvcrt` para leer el teclado. El menú permite consultar las articulaciones, verificar la cinemática, probar la cámara y la cinta, e iniciar el ciclo automático. `Ctrl + C` detiene el sistema.
