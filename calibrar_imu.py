#!/usr/bin/env python3
"""
calibrar_imu.py - calibrates the BNO055 and saves the offsets to bno055_calib.json (this folder).

    python3 calibrar_imu.py      # stop main.py first: both use the IMU
"""
import json
import os
import time

import board
import adafruit_bno055

CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bno055_calib.json")


def main():
    i2c = board.I2C()
    sensor = adafruit_bno055.BNO055_I2C(i2c)

    # 1. Cargar offsets previos (A y G) en modo CONFIG
    try:
        with open(CALIB_FILE, "r") as f:
            cal = json.load(f)
        sensor.mode = adafruit_bno055.CONFIG_MODE
        time.sleep(0.05)
        if "accel" in cal:
            sensor.offsets_accelerometer = tuple(cal["accel"])
        if "gyro" in cal:
            sensor.offsets_gyroscope = tuple(cal["gyro"])
        if "radius_accel" in cal:
            sensor.radius_accelerometer = cal["radius_accel"]
        print("Offsets previos de A y G cargados correctamente.")
    except FileNotFoundError:
        print("No se encontró bno055_calib.json, iniciando desde cero.")

    # 2. Cambiar a modo NDOF para poder calibrar M y S
    sensor.mode = adafruit_bno055.NDOF_MODE
    time.sleep(0.05)

    print("\nModo NDOF activo. Mueve el sensor en forma de 8 (lejos de metales) para subir M y S a 3...\n")

    try:
        while True:
            s, g, a, m = sensor.calibration_status
            euler = sensor.euler
            print(f"Cal [S:{s} G:{g} A:{a} M:{m}] | Euler: {euler}")

            if s == 3 and m == 3 and g == 3 and a == 3:
                print("\n¡Calibración completa [S:3 G:3 A:3 M:3]!")
                sensor.mode = adafruit_bno055.CONFIG_MODE
                time.sleep(0.05)
                nueva_cal = {
                    "mode": "NDOF",
                    "accel": list(sensor.offsets_accelerometer),
                    "gyro": list(sensor.offsets_gyroscope),
                    "mag": list(sensor.offsets_magnetometer),
                    "radius_accel": sensor.radius_accelerometer,
                    "radius_mag": sensor.radius_magnetometer,
                }
                with open(CALIB_FILE, "w") as f:
                    json.dump(nueva_cal, f)
                print(f"Nueva calibración NDOF guardada en {CALIB_FILE}:")
                print(json.dumps(nueva_cal))
                break

            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nLectura detenida por el usuario.")


if __name__ == "__main__":
    main()
