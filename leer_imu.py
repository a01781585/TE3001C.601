#!/usr/bin/env python3
"""
leer_imu.py - BNO055 IMU (I2C) with the saved NDOF calibration.

    python3 leer_imu.py          # print the readings (stop main.py first)

main.py imports ImuReader: it reads the IMU in the background, reconnects by itself
and never stops the rest of the rover if the sensor or its library is missing.

Needs: pip install adafruit-circuitpython-bno055
"""
import json
import os
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "bno055_calib.json")
if not os.path.exists(CALIB_FILE):      # old location on the Pi
    CALIB_FILE = "/home/eva/imu_bno055/bno055_calib.json"

PERIOD_S = 0.1          # time between readings
STALE_S = 1.0           # a reading older than this is not used
MAX_ERRORS = 10         # bad readings in a row before the sensor is started again
RETRY_S = 3.0           # wait before trying to start the sensor again


def iniciar_imu(calib_path=CALIB_FILE):
    import board                        # imported here so main.py runs without the library
    import adafruit_bno055

    i2c = board.I2C()
    sensor = adafruit_bno055.BNO055_I2C(i2c)

    with open(calib_path, "r") as f:
        cal = json.load(f)

    # Cargar offsets en modo CONFIG
    sensor.mode = adafruit_bno055.CONFIG_MODE
    time.sleep(0.05)

    sensor.offsets_accelerometer = tuple(cal["accel"])
    sensor.offsets_gyroscope = tuple(cal["gyro"])
    sensor.offsets_magnetometer = tuple(cal["mag"])
    sensor.radius_accelerometer = cal["radius_accel"]
    sensor.radius_magnetometer = cal["radius_mag"]

    # Activar modo NDOF (9 ejes)
    sensor.mode = adafruit_bno055.NDOF_MODE
    time.sleep(0.05)
    return sensor


def valid_euler(euler):
    """(heading, roll, pitch) in degrees, or None. The BNO055 can return None or garbage."""
    if not euler or len(euler) != 3 or any(v is None for v in euler):
        return None
    heading, roll, pitch = euler
    if not (-0.1 <= heading <= 360.1 and abs(roll) <= 180.1 and abs(pitch) <= 180.1):
        return None
    return float(heading), float(roll), float(pitch)


class ImuReader:
    def __init__(self, start_sensor=iniciar_imu):
        self._start_sensor = start_sensor
        self._latest = None             # ((heading, roll, pitch), (S, G, A, M), time)
        self.error = "starting..."
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def reading(self):
        """(euler, calibration) of a recent valid reading, or None."""
        latest = self._latest
        if latest is None or time.time() - latest[2] > STALE_S:
            return None
        return latest[0], latest[1]

    def message(self):
        """{"t":"imu",...} for the ESP32 (centidegrees), or None."""
        now = self.reading()
        if now is None:
            return None
        heading, roll, pitch = now[0]
        return {"t": "imu", "h": int(round(heading * 100)) % 36000,
                "p": int(round(pitch * 100)), "r": int(round(roll * 100))}

    def summary(self):
        now = self.reading()
        if now is None:
            return f"no data ({self.error})"
        (heading, roll, pitch), (s, g, a, m) = now
        return f"heading {heading:.1f} roll {roll:.1f} pitch {pitch:.1f} | cal S{s} G{g} A{a} M{m}"

    def _run(self):
        sensor, errors = None, 0
        while not self._stop.is_set():
            try:
                if sensor is None:
                    sensor, errors = self._start_sensor(), 0
                euler = valid_euler(sensor.euler)
                if euler is None:
                    raise ValueError("invalid reading")
                self._latest = (euler, tuple(sensor.calibration_status), time.time())
                self.error, errors = "reading too old", 0
            except ImportError as e:            # library not installed: retrying will not help
                self.error = f"{e} - pip install adafruit-circuitpython-bno055"
                return
            except Exception as e:              # I2C glitch, sensor unplugged, bad calibration file
                self.error = str(e)[:80] or type(e).__name__
                errors += 1
                if sensor is None or errors >= MAX_ERRORS:
                    sensor = None
                    self._stop.wait(RETRY_S)
            self._stop.wait(PERIOD_S)


def main():
    sensor = iniciar_imu()
    print("IMU iniciada con calibración NDOF cargada.\n")
    try:
        while True:
            euler = sensor.euler          # (Heading/Yaw, Roll, Pitch) en grados
            s, g, a, m = sensor.calibration_status
            print(f"Euler: {euler} | Cal [S:{s} G:{g} A:{a} M:{m}]")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nLectura detenida.")


if __name__ == "__main__":
    main()
