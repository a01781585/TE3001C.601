# Rover INA Motores Teclado

Código del rover del curso **TE3001C Tecnologías Espaciales** (Tec de Monterrey): un rover con posicionamiento, seguimiento y evasión de obstáculos.

La **Raspberry Pi 4** hace la percepción (LiDAR, IMU, cámara). El **ESP32-S3** del rover controla motores y servos, y una **ESP32 con LoRa** hace de estación base.

```
 Sensores ──► Raspberry Pi 4 ──WiFi (TCP, JSON)──► ESP32-S3 (rover) ──LoRa 433 MHz──► ESP32 base ──USB──► PC
 LiDAR · IMU · cámara                             motores · servos · encoders · INA                 (dashboard)
```

## Contenido

| Carpeta | Qué contiene |
|---|---|
| [`rasp/`](rasp) | Código Python de la Raspberry Pi 4 |
| [`Rover_INAMotores_Teclado/`](Rover_INAMotores_Teclado) | Firmware del ESP32-S3 del rover (Arduino) |
| [`Base_INAMotores_Teclado/`](Base_INAMotores_Teclado) | Firmware de la estación base LoRa (Arduino) |

El dashboard de la PC (Tkinter) no está en este repositorio.

## Raspberry Pi (`rasp/`)

| Archivo | Función |
|---|---|
| `main.py` | Lanza todos los módulos desde una terminal: ciclo del LiDAR, IMU, cámara y enlace con el ESP32 |
| `radar_v2.py` | Lee el LiDAR por UART (paquetes `AA55`, checksum XOR) y bloquea o libera 8 sectores de 45° con filtro por votos, mediana e histéresis |
| `deteccion.py` | Detección de objetos con YOLO26s en ONNX (OpenCV `dnn`), sin internet |
| `color_forma.py` | Color (HSV) y forma (contornos) de cada objeto detectado |
| `star_tracker.py` | Detecta estrellas con la cámara y estima el cambio de rumbo; también lee marcadores |
| `checkpoints.py` | Checkpoints con ArUco o QR y memoria de la trayectoria |
| `leer_imu.py`, `calibrar_imu.py` | IMU BNO055 por I²C y su calibración (`bno055_calib.json`) |
| `rover_link.py` | Enlace WiFi con el ESP32-S3: TCP en el puerto 5000, un JSON por línea |
| `compresion.py` | Comprime detecciones (con foto WebP de 160×90) y reportes para enviarlos por LoRa, con CRC32 |
| `reporte.py` | Genera un reporte HTML de la misión a partir de los logs |
| `yolo26s.onnx` | Modelo YOLO26s preentrenado con COCO (80 clases), unos 38 MB |

### Uso

Dependencias aproximadas: `opencv-python`, `numpy`, `pyserial`, `adafruit-circuitpython-bno055`.

```bash
cd rasp
python3 calibrar_imu.py          # una vez; antes detén main.py
python3 star_tracker.py --make-dark   # una vez, con el lente tapado
python3 main.py                  # todo junto
```

Opciones útiles de `main.py`: `--radar` (solo LiDAR), `--stars` (solo estrellas), `--no-detect` (sin YOLO), `--no-imu`, `--no-link` (sin ESP32) y `--host IP` (dirección del ESP32; por defecto prueba `rover-esp32.local` y `192.168.4.1`).

Notas:
- El LiDAR y la cámara solo pueden usarse por un proceso a la vez.
- Si el LiDAR deja de enviar datos, el frente y la parte trasera se reportan como bloqueados.
- `checkpoints.json` guarda posiciones de ejemplo de una prueba anterior.

## Firmware del rover (`Rover_INAMotores_Teclado/`)

Se abre `Rover_INAMotores_Teclado.ino` con Arduino IDE (placa ESP32-S3). Usa `ArduinoJson`, `LoRa` y `Adafruit_PWMServoDriver`.

- `Rover_INAMotores_Teclado.ino`: motores por PWM (PCA9685), servos, sensores INA y protocolo LoRa.
- `PiLink.h`: servidor TCP que recibe los datos de la Raspberry Pi.
- `AutoPilot.h`: modo autónomo. Avanza, se detiene ante un obstáculo, toma foto, esquiva con giros de 90° medidos por encoder y retoma el rumbo. También tiene modo misión (ir a una distancia, dar media vuelta y regresar).
- `Encoders.h`: encoders en cuadratura de los motores M3 (izquierdo) y M5 (derecho).
- `Paquetes.h`: paquetes comprimidos de la Raspberry Pi (detección y reporte) y su envío por LoRa (ID 5, cámara).

**Antes de compilar:** abre `PiLink.h` y pon el nombre y la contraseña de tu red WiFi. No subas tus credenciales reales al repositorio.

## Estación base (`Base_INAMotores_Teclado/`)

Recibe por LoRa los datos del rover y los entrega por USB a 115200 baudios al dashboard de la PC.

## Protocolo LoRa

JSON compacto de máximo 64 bytes, con las claves `v` (versión), `r` (origen), `i` (ID del dato), `o` (operación), `s` (secuencia), `p` (página) y `d` (datos). Operaciones: GET, DATA, SET, ACK, ERROR y HEARTBEAT.

Hay tres perfiles de radio: S (rápido, ~58 ms por paquete), M (~452 ms) y E (largo alcance, ~2.3 s).

## Créditos

Proyecto del curso TE3001C Tecnologías Espaciales, Tec de Monterrey.
