#!/bin/sh
# Host tests for firmware/dtr_esp32_flight_driver (no ESP32 toolchain needed).
set -eu
repo=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
src="$repo/firmware/dtr_esp32_flight_driver"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT HUP INT TERM
cxx=${CXX:-c++}
flags="-std=c++17 -Wall -Wextra -Werror -Wconversion -Wshadow -g -O1 -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined"

echo "== unit tests"
# shellcheck disable=SC2086
"$cxx" $flags "$src/test/test_flight_driver.cpp" -o "$work/unit"
"$work/unit"

for dry in 0 1; do
  echo "== sketch harness, DTR_BENCH_DRY_RUN=$dry"
  # shellcheck disable=SC2086
  "$cxx" $flags -DDTR_BENCH_DRY_RUN=$dry -I "$src/test/arduino_shim" -x c++ \
    "$src/test/test_sketch_harness.cpp" -o "$work/sketch$dry"
  "$work/sketch$dry"
done
echo "flight driver: all host tests passed"
