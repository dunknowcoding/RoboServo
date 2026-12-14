#!/usr/bin/env bash
# Install STM32duino 3.1.0 first.
set -eu
root="$(cd "$(dirname "$0")/.." && pwd)"
for target in Nucleo_64:pnum=NUCLEO_G071RB Nucleo_64:pnum=NUCLEO_F303RE Nucleo_144:pnum=NUCLEO_F767ZI
do
    for sketch in BasicServo MultipleServos ServoAndMotor Pca9685Servos
    do
        echo "Building $sketch for $target"
        arduino-cli compile --fqbn "STMicroelectronics:stm32:$target" \
            --library "$root" "$@" "$root/examples/$sketch"
    done
done
