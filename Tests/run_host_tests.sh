#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
test_build_dir=$(mktemp -d /tmp/linerobot-tests.XXXXXX)
trap 'rm -rf "$test_build_dir"' EXIT HUP INT TERM
for test_name in lyapunov robot; do
  "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=undefined,float-cast-overflow \
    -ITests/host -ICore/Robot "Tests/host/test_${test_name}.c" \
    Core/Robot/lyapunov.c Core/Robot/line_error.c \
    Core/Robot/fork_navigation.c -lm \
    -o "$test_build_dir/test_${test_name}"
  UBSAN_OPTIONS=halt_on_error=1 "$test_build_dir/test_${test_name}"
done
