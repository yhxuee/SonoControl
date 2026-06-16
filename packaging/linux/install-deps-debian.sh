#!/usr/bin/env bash
#
# Install the build + runtime dependencies for SonoControl on Debian/Ubuntu.
#
# Targets Debian 12 (Bookworm) / Ubuntu 22.04+ where Qt 6 is packaged as
# qt6-base-dev (which provides the Widgets and Network modules the GUI needs).
# On older releases without Qt 6, install qtbase5-dev instead — CMake
# auto-detects Qt 6 first and falls back to Qt 5.
#
set -euo pipefail

SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
  SUDO="sudo"
fi

$SUDO apt-get update
$SUDO apt-get install -y \
  build-essential \
  cmake \
  ninja-build \
  file \
  qt6-base-dev

cat <<'EOF'

Dependencies installed.
  - build-essential / cmake / ninja-build : compiler + build system
  - file                                  : required by dpkg-shlibdeps for .deb packaging
  - qt6-base-dev                          : Qt 6 Widgets + Network (the GUI)

If qt6-base-dev is unavailable on your release, run instead:
  sudo apt-get install -y qtbase5-dev
EOF
