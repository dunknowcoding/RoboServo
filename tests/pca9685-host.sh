#!/usr/bin/env bash
set -eu
out=$(mktemp)
trap 'rm -f "$out"' EXIT
c++ -std=c++11 -Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all \
  -Itests/pca-host -Isrc tests/pca9685.cpp src/RoboDrivers.cpp -o "$out"
"$out"
