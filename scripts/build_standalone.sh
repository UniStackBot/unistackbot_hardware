#!/usr/bin/env bash
set -euo pipefail
usage() {
  echo "Usage: $0 --common-prefix DIR --prefix DIR"
}
common=
prefix=
while (($#)); do
  case "$1" in
    --common-prefix) common=${2:?missing common prefix}; shift 2 ;;
    --prefix) prefix=${2:?missing install prefix}; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
[[ -n $prefix && -n $common ]] || { usage >&2; exit 2; }
root=$(cd "$(dirname "$0")/.." && pwd)
common=$(realpath "$common")
config="$common/lib/cmake/unistackbot_common"
[[ -f $config/unistackbot_commonConfig.cmake ]] || {
  echo "Missing unistackbot_common installation in $common" >&2
  exit 1
}
mkdir -p "$prefix"
prefix=$(realpath "$prefix")
build=$(mktemp -d)
trap 'rm -rf -- "$build"' EXIT
for pkg in protocol statemachine bus serial_master canfd_master udp_board_master; do
  cmake -S "$root/$pkg" -B "$build/$pkg" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_PREFIX_PATH="$prefix;$common"
  cmake --build "$build/$pkg" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
  cmake --install "$build/$pkg"
done
