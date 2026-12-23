# Firmware del robot SCARA (ESP32)

> Control PID de los motores DC, manejo de servos y comunicación TCP. Parte del proyecto [Robot SCARA con visión artificial](../README.md).

## Descripción del Hardware

### Motores y Encoders
- **Motor 1 (q1)**: Motor DC con encoder
  - DIR: Pin 25
  - PWM: Pin 26 (LEDC canal 8)
  - ENC A: Pin 34
  - ENC B: Pin 35
- **Motor 2 (q2)**: Motor DC con encoder
  - DIR: Pin 18
  - PWM: Pin 19 (LEDC canal 9)
  - ENC A: Pin 5
  - ENC B: Pin 17

### Servos
- **Servo q3 (SG90)**: Pin 14
- **Servo q4 (HK15138)**: Pin 27

### Otros
- **Relé/Vacío**: Pin 22
- Frecuencia PWM: 20 kHz
- Resolución PWM: 8 bits (0-255)

### Mecánica
- **PPR (Pulses Per Revolution)**: 11 - Número de pulsos por revolución del encoder del motor
- **Relación de engranaje**: 110:1 - Reducción de velocidad del gearbox
- **CPR (Counts Per Revolution)**: 4840 - Conteos totales por revolución (PPR × Gear Ratio × 4 para codificación en cuadratura)

## Características del Software

- Control PID discreto para motores DC
- Desaceleración automática cerca del objetivo
- Filtro PWM para movimientos suaves
- Boost para fricción estática
- Comunicación serial (115200 baud)
- Servidor TCP en puerto 5000
- Cliente para sistema de visión (puerto 6001)
- Comandos para control manual y automático

## Instalación

### Requisitos
- PlatformIO (para compilación y carga)
- ESP32
- Librerías Arduino: WiFi, ESP32Servo

### Configuración
1. Clona o descarga el proyecto.
2. Abre la carpeta `firmware/` en PlatformIO.
3. Configura la red WiFi en el código (variables `ssid` y `password`).
4. Compila y carga el código al ESP32.

## Uso

### Conexión
- El ESP32 se conecta automáticamente a la red WiFi configurada.
- Servidor TCP activo en puerto 5000.
- Comunicación serial a 115200 baud.

### Comandos Serial/TCP

#### Estado y Control Básico
- `?`: Muestra el estado actual (ángulos, objetivos)
- `ZERO`: Resetea encoders de ambos motores a 0
- `ZERO1`: Resetea encoder del motor 1
- `ZERO2`: Resetea encoder del motor 2
- `STOP`: Detiene el movimiento y resetea PID
- `HOME`: Mueve q1 y q2 a 0°
- `SEARCH`: Mueve q1 a 90°, q2 a 0°

#### Movimiento de Motores
- `q1 <grados>`: Mueve motor 1 al ángulo especificado (-90° a 90°)
- `q2 <grados>`: Mueve motor 2 al ángulo especificado (-90° a 90°)
- `m <q1> <q2>`: Mueve ambos motores a los ángulos especificados
- `Q <q1> <q2> <q3> <q4>`: Mueve todas las articulaciones

#### Servos
- `q3 <grados>`: Mueve servo q3 (0° a 180°)
- `q4 <grados>`: Mueve servo q4 (0° a 180°)

#### Otros
- `PUMP0`: Apaga el relé
- `PUMP1`: Enciende el relé
- `ENCODER`: Muestra los ángulos actuales de los encoders
- `STATE`: Envía el estado por serial y TCP
- `CONNECT <IP>`: Configura la IP del servidor de visión
- `DETECT`: Solicita detección al sistema de visión

### Comunicación con el sistema de visión
- Configura la IP del servidor de visión con `CONNECT <IP>`.
- Usa `DETECT` para obtener coordenadas y tipo de objeto detectado.
- La respuesta incluye X, Y en mm, ángulo y tipo de objeto.

## Parámetros de Control

### PID
- Kp: 0.18
- Ki: 0.028
- Kd: 0.0
- Límite integral: ±60
- Filtro derivativo: α = 0.30

### PWM
- Motor 1: Mín 35, Máx 55
- Motor 2: Mín 30, Máx 45
- Filtro PWM: α = 0.25
- Boost fricción: 19 PWM, se apaga a 25°

### Desaceleración
- Inicia a 15° del objetivo
- Factor mínimo: 30%

## Ejemplos de Uso

### Inicialización y Movimiento Básico
```
ZERO
HOME
q1 45
q2 -30
```

### Movimiento Completo con Servos
```
Q 30 -20 90 45
```

### Integración con Visión
```
CONNECT 192.168.1.100
DETECT
```

### Monitoreo Continuo
```
?
STATE
```

## Solución de Problemas

### Problemas de Conexión WiFi
- Verifica que las credenciales `ssid` y `password` sean correctas.
- Asegúrate de que la red esté en el rango del ESP32.

### Motores no responden
- Verifica las conexiones de pines y encoders.
- Ajusta los límites PWM si es necesario.
- Usa `ENCODER` para verificar lecturas.

### Servos vibran
- Reduce la velocidad de movimiento en `moverLento()`.
- Verifica la alimentación de los servos.

### PID inestable
- Ajusta las ganancias Kp, Ki, Kd.
- Verifica el sentido de giro (SIGN_DIR_M1/M2).

### Comunicación TCP falla
- Confirma que el puerto 5000 no esté bloqueado.
- Usa herramientas como `telnet` para probar la conexión.

## Notas de Desarrollo

- El PID usa tiempo real con `micros()` para mayor precisión.
- Anti-windup por clamp en la integral.
- Movimiento lento de servos para evitar vibraciones.
- Comunicación TCP sin delay para respuestas rápidas.
