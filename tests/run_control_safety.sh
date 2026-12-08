#!/bin/sh
set -eu
repo_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp /tmp/reach-car-safety.XXXXXX)
trap 'rm -f "$test_binary"' EXIT
cd "$repo_dir"
cc -std=c11 -Wall -Wextra -Werror -Itests/stubs -ICar_Project/User/config -ICar_Project/User/app -ICar_Project/User/bsp \
  tests/control_safety.c Car_Project/User/app/app_car.c Car_Project/User/app/app_protocol.c \
  Car_Project/User/app/app_param.c Car_Project/User/app/app_scheduler.c Car_Project/User/app/app_control.c \
  -lm -o "$test_binary"
"$test_binary"
