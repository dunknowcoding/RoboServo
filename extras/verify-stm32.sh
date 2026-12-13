#!/usr/bin/env bash
# Install STMicroelectronics:stm32@3.1.0 from the STM32duino Boards Manager index first.
# Usage: bash extras/verify-stm32.sh [additional arduino-cli compile options]
set -eu
root="$(cd "$(dirname "$0")/.." && pwd)"
for target in GenF1:pnum=BLUEPILL_F103C8 Nucleo_64:pnum=NUCLEO_F103RB \
              Nucleo_64:pnum=NUCLEO_F446RE Nucleo_64:pnum=NUCLEO_G474RE \
              Nucleo_64:pnum=NUCLEO_L476RG Nucleo_144:pnum=NUCLEO_H743ZI
do
    for sketch in PlatformSmoke MotorPwm ServoAndMotor
    do
        echo "Building $sketch for $target"
        arduino-cli compile --fqbn "STMicroelectronics:stm32:$target" \
            --library "$root" "$@" "$root/examples/$sketch"
    done
done
