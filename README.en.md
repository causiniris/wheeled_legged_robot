# ESP32 wheeled-leg robot

[中文说明](./README.md)

This repository contains the ESP32 fixed-leg balance controller, separate MT6701 and motor diagnostics, motor-identification experiments, and Python viewers. The firmware uses PlatformIO with the Arduino framework and SimpleFOC 2.3.3.

    pio run
    pio run -e balance_car_new -t upload
    python tools/balance_viewer.py --port COM10

Support the chassis with the wheels clear of the ground before resetting or flashing. FOC alignment moves both wheels at startup. See the [balance guide](./README_balance_new.md) and [wiring guide](./WIRING_I2C_new.md).
