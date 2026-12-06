#!/bin/sh
# Host tests for firmware/dtr_esp32_flight_driver (no ESP32 toolchain needed).
set -eu
repo=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
src="$repo/firmware/dtr_esp32_flight_driver"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT HUP INT TERM
cxx=${CXX:-c++}
flags="-std=c++17 -Wall -Wextra -Werror -Wconversion -Wshadow -g -O1 -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined"

for cfg in "1:1" "1:0" "0:0"; do
  airframe=${cfg%:*}
  esc3d=${cfg#*:}
  echo "== unit tests (DTR_AIRFRAME_4FAN=$airframe, DTR_ESC_3D_MODE=$esc3d)"
  # shellcheck disable=SC2086
  "$cxx" $flags -DDTR_AIRFRAME_4FAN=$airframe -DDTR_ESC_3D_MODE=$esc3d \
    "$src/test/test_flight_driver.cpp" -o "$work/unit_${airframe}_${esc3d}"
  "$work/unit_${airframe}_${esc3d}"

  for dry in 0 1; do
    echo "== sketch harness (DTR_AIRFRAME_4FAN=$airframe, DTR_ESC_3D_MODE=$esc3d, DTR_BENCH_DRY_RUN=$dry)"
    # shellcheck disable=SC2086
    "$cxx" $flags -DDTR_AIRFRAME_4FAN=$airframe -DDTR_ESC_3D_MODE=$esc3d -DDTR_BENCH_DRY_RUN=$dry \
      -I "$src/test/arduino_shim" -x c++ \
      "$src/test/test_sketch_harness.cpp" -o "$work/sketch_${airframe}_${esc3d}_${dry}"
    "$work/sketch_${airframe}_${esc3d}_${dry}"
  done
done
echo "flight driver: all host tests passed"
