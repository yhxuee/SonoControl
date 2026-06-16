#!/usr/bin/env bash
#
# Build an installable .deb for SonoControl (GUI + CLI) on Debian/Ubuntu.
#
# Usage:
#   packaging/linux/build-deb.sh [QT_CMAKE_PREFIX_PATH]
#
# QT_CMAKE_PREFIX_PATH is optional; pass it only when Qt lives in a
# non-standard location (e.g. /opt/Qt/6.6.0/gcc_64).
#
# The resulting package installs:
#   /usr/bin/sonocontrol_gui, /usr/bin/sonocontrol
#   /usr/share/applications/sonocontrol.desktop   (app-menu launcher)
#   /usr/share/icons/hicolor/scalable/apps/sonocontrol.svg
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD_DIR="${ROOT}/build-deb"
QT_CMAKE_PATH="${1:-}"

args=(-S "$ROOT" -B "$BUILD_DIR"
      -DCMAKE_BUILD_TYPE=Release
      -DCMAKE_INSTALL_PREFIX=/usr)
if command -v ninja >/dev/null 2>&1; then
  args+=(-G Ninja)
fi
if [[ -n "$QT_CMAKE_PATH" ]]; then
  args+=("-DCMAKE_PREFIX_PATH=$QT_CMAKE_PATH")
fi

cmake "${args[@]}"
cmake --build "$BUILD_DIR"

( cd "$BUILD_DIR" && cpack -G DEB )

echo
echo "Built package(s):"
ls -1 "$BUILD_DIR"/*.deb
echo
echo "Install with:  sudo apt install ./build-deb/<package>.deb"
