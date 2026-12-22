#!/usr/bin/env bash
# Build test clients against installed libraries, without ROS or physical devices.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
prefix=$(realpath "${1:?usage: test_offline.sh INSTALL_PREFIX [COMMON_PREFIX]}")
common=$(realpath "${2:-$prefix}")
build=$(mktemp -d)
trap 'rm -rf -- "$build"' EXIT
cd "$build"
flags=(-std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread
       -I"$prefix/include" -I"$common/include"
       -I"$root/protocol/test/oracle_startouch" -I"$root/protocol/test/oracle_unitree_demo")
if [[ " ${CXXFLAGS:-} " == *" -Werror "* ]]; then flags+=(-Werror); fi
libs=(-L"$prefix/lib" -Wl,-rpath,"$prefix/lib" -lunistackbot_serial -lunistackbot_canfd -lunistackbot_udp_board
      -lunistackbot_bus -lunistackbot_statemachine -lunistackbot_protocol -lyaml-cpp)
g++ "${flags[@]}" -c "$root"/protocol/test/oracle*/*.cpp
for src in "$root"/{protocol,statemachine,bus,serial_master}/test/test_*.cpp \
           "$root"/udp_board_master/test/test_{rtt,udp_master_v2}.cpp; do
  name=$(basename "$src" .cpp)
  echo "== $name =="
  extra=()
  if [[ $name == test_termios_fd ]]; then
    extra=("$root/serial_master/src/termios_transport.cpp" -Wl,--wrap=ioctl,--wrap=close)
  fi
  g++ "${flags[@]}" "$src" ./*.o "${extra[@]}" "${libs[@]}" -o "$name"
  # Keep runtime diagnostics with the test output, separate from compiler stderr.
  if [[ $name == test_hardware_config ]]; then
    "./$name" "$prefix/share/unistackbot_bus/config/robots" 2>&1
  else
    "./$name" 2>&1
  fi
done
