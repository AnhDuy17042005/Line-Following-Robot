#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
test_build_dir=$(mktemp -d /tmp/linerobot-tests.XXXXXX)
trap 'rm -rf "$test_build_dir"' EXIT HUP INT TERM
test_names="color_sensor color_error line_adc calibration_log lyapunov robot"
test_options=""
if [ "${1:-}" = "--uart" ]; then
  test_names="robot"
  test_options="-DROBOT_UART_TEST_ONLY"
elif [ "${1:-}" = "--color" ]; then
  test_names="color_sensor"
elif [ "${1:-}" = "--color-error" ]; then
  test_names="color_error"
elif [ "${1:-}" = "--fork" ]; then
  test_names="fork_capture fork_reference"
fi
for test_name in $test_names; do
  "${CC:-cc}" $test_options -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=undefined,float-cast-overflow \
    -ITests/host -ICore/Robot "Tests/host/test_${test_name}.c" \
    Core/Robot/line_error.c -lm \
    -o "$test_build_dir/test_${test_name}"
  UBSAN_OPTIONS=halt_on_error=1 "$test_build_dir/test_${test_name}"
done
python3 Tests/test_telemetry.py
