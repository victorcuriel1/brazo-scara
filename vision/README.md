# Visión artificial del robot SCARA

> Detección, clasificación y localización de blísteres con YOLOv8 y ArUco. Parte del proyecto [Robot SCARA con visión artificial](../README.md).

## Características Principales

- **Detección de Blísteres**: Utiliza YOLOv8 para identificar blísteres en tiempo real
- **Clasificación por Color**: Detecta colores: Azul, Negro, Rojo, Verde
- **Estado de Sellado**: Determina si el blíster está sellado o no basado en la presencia de huecos
- **Sistema de Referencia Mundial**: Usa marcadores ArUco para establecer coordenadas en mm
- **Cálculo de Ángulo Robusto**: Emplea PCA para determinar la orientación del blíster
- **Suavizado Temporal**: Filtros para reducir ruido en posiciones y ángulos
- **Servidor TCP**: Comunicación con otros sistemas (ej: robot SCARA)
- **Interfaz Visual**: Visualización en tiempo real con OpenCV

## Requisitos del Sistema

- Python 3.8 o superior
- Cámara USB/Webcam
- Marcadores ArUco 4x4 (IDs: 0, 1, 3, 4) colocados en las esquinas del área de trabajo

## Instalación

```bash
pip install -r requirements.txt
```

El modelo entrenado, `best.pt`, está incluido en esta carpeta y se carga automáticamente. Los resultados del entrenamiento se encuentran en `training/`.

#### Clases del Modelo YOLO
El modelo detecta las siguientes clases:
- **Blísteres por color**: Azul, Negro, Rojo, Verde
- **Huecos**: Para determinar estado de sellado

## Configuración del Entorno

### Marcadores ArUco
Coloque los marcadores ArUco en las esquinas del área de trabajo según el siguiente esquema:

```
ID 1 (arriba izquierda)    ID 0 (arriba derecha)
          ┌─────────────────────┐
          │                     │
          │     Área de         │
          │     Trabajo         │
          │                     │
          └─────────────────────┘
ID 4 (abajo izquierda)     ID 3 (abajo derecha)
```

### Dimensiones del Mundo
Configure las dimensiones físicas en el código:
```python
WORLD_WIDTH_MM = 353.7   # Ancho del área en mm
WORLD_HEIGHT_MM = 236.2  # Alto del área en mm
```

## Uso

### Ejecución Básica
```bash
python VisionFinal.py
```

### Parámetros de Línea de Comandos
```bash
python VisionFinal.py --camera 1 --width 1280 --height 720 --model best.pt --conf 0.3
```

**Parámetros disponibles:**
- `--camera`: Índice de la cámara (default: 1)
- `--width`: Ancho del frame (default: 1280)
- `--height`: Alto del frame (default: 720)
- `--model`: Ruta al modelo YOLO (.pt) o "auto" para búsqueda automática (default: "auto")
- `--conf`: Confianza mínima de YOLO (default: 0.30)
- `--imgsz`: Tamaño de entrada de YOLO (default: 640)

### Controles Durante la Ejecución
- **ESC** o **q**: Salir del programa
- **c**: Recalibrar el sistema de coordenadas (presionar cuando todos los ArUco sean visibles)

## Protocolo TCP

El sistema actúa como servidor TCP en el puerto 6001.

### Comando del Cliente
```
DETECT\n
```

### Respuesta del Servidor
Para blíster sellado detectado:
```
OBJ Ymm Xmm angulo color\n
```
Ejemplo:
```
OBJ 50.25 120.80 45.30 Azul\n
```

Para ningún blíster sellado:
```
OBJ 0.00 0.00 0.00 NONE\n
```

## Algoritmos Implementados

### 1. Homografía con ArUco
- Detecta marcadores ArUco para establecer transformación pixel ↔ mundo
- Calcula matriz de homografía para conversión de coordenadas

### 2. Clasificación de Blísteres
- **Color**: Clasificación por red neuronal (YOLO)
- **Sellado**: Detección de huecos dentro del área del blíster

### 3. Cálculo de Ángulo Robusto
- Extracción de contornos usando Canny + morfología
- Proyección a coordenadas del mundo
- Análisis PCA para determinar eje principal
- Suavizado temporal con mediana y clustering angular

### 4. Filtros y Suavizado
- EMA (Exponential Moving Average) para posiciones
- Mediana temporal para ángulos
- Clustering angular para eliminar outliers

## Salida Visual

La interfaz muestra:
- Blísteres detectados con bounding boxes coloreadas
- Estado de sellado (verde = sellado, rojo = no sellado)
- Coordenadas del mundo (X, Y en mm)
- Ángulo de orientación
- Área de trabajo delimitada por ArUco
- FPS y estado de calibración

## Configuración Avanzada

### Parámetros de Ángulo
```python
ANGLE_WINDOW_SEC = 3.0    # Ventana temporal para clustering
ANGLE_BIN_SIZE = 4.0      # Tamaño de bins para agrupamiento
ANGLE_MIN_COUNT = 10      # Mínimo de muestras para cluster válido
```

### Filtros
```python
MAX_HISTORY = 7           # Historial para mediana
ALPHA_CENTER = 0.30       # Peso para suavizado de centro
```

### Recorte de Área
```python
CROP_SIZE_MM_X = 70.0     # Recorte horizontal en esquinas
CROP_SIZE_MM_Y = 65.0     # Recorte vertical en esquinas
```

## Solución de Problemas

### Problemas de Calibración
- Asegúrese de que todos los 4 ArUco sean visibles
- Verifique que los IDs correspondan al esquema definido
- Presione 'c' para recalibrar manualmente

### Detección de Blísteres
- Ajuste el umbral de confianza (`--conf`)
- Verifique la iluminación del área de trabajo
- Entrene el modelo YOLO con más datos si es necesario

### Problemas de Ángulo
- Mejore la iluminación para mejor extracción de contornos
- Ajuste parámetros de Canny y morfología
- Verifique que el blíster tenga forma elongada (no circular)

### Conexión TCP
- Verifique que el puerto 6001 no esté bloqueado
- Confirme que el cliente envíe exactamente "DETECT\n"

## Arquitectura del Sistema

```
┌─────────────────┐    ┌──────────────────┐    ┌─────────────────┐
│     Cámara      │ -> │   Procesamiento  │ -> │    Servidor     │
│                 │    │   YOLO + ArUco  │    │      TCP        │
└─────────────────┘    └──────────────────┘    └─────────────────┘
                              │
                              v
                       ┌──────────────────┐
                       │   Robot SCARA   │
                       │   (Cliente)     │
                       └──────────────────┘
```

## Dependencias

- **OpenCV**: Procesamiento de imágenes y visión
- **Ultralytics YOLO**: Detección de objetos
- **NumPy**: Cálculos numéricos
- **Socket**: Comunicación TCP

## Prueba de la conexión

```bash
# Ejecutar con configuración personalizada
python VisionFinal.py --camera 0 --width 1920 --height 1080 --conf 0.5

# En otra terminal, solicitar una detección
echo "DETECT" | nc localhost 6001
```
