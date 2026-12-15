#!/usr/bin/env bash
# Compiles the lidar-inertial odometry library (a port of DLIO, see LICENSE-DLIO) for this
# machine, next to the Python package that loads it:
#
#   src/agibot_x2/lio/native/build.sh [OUT_DIR]
#
# Writes _lio.<os>-<arch>.so (for example _lio.linux-aarch64.so). It has a C interface
# (src/capi.cpp) loaded with ctypes, so it does not depend on the Python version.
# Needs a C++17 compiler and Eigen 3 headers: EIGEN_INCLUDE, else /usr/include/eigen3,
# /usr/local/include/eigen3 or Homebrew's.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
out="${1:-$(dirname "$here")}"
cxx="${CXX:-c++}"
tag="$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m)"
lib="$out/_lio.$tag.so"
tmp="$lib.$$.tmp"
trap 'rm -f "$tmp"' EXIT

eigen="${EIGEN_INCLUDE:-}"
if [ -z "$eigen" ]; then
    for candidate in /usr/include/eigen3 /usr/local/include/eigen3 /opt/homebrew/include/eigen3; do
        if [ -f "$candidate/Eigen/Core" ]; then
            eigen="$candidate"
            break
        fi
    done
fi
if [ -z "$eigen" ] || [ ! -f "$eigen/Eigen/Core" ]; then
    echo "no Eigen 3 headers: set EIGEN_INCLUDE or install libeigen3-dev" >&2
    exit 1
fi

extra=()
if [ "$(uname -s)" = "Linux" ]; then
    # The robot's C++ runtime may be older than the build machine's.
    extra+=(-static-libstdc++ -static-libgcc)
fi

"$cxx" -std=c++17 -O3 -DNDEBUG -fPIC -shared -Wall -Wno-unused-function \
    -I"$here/include" -I"$eigen" \
    "$here/src/nano_gicp.cpp" "$here/src/lio.cpp" "$here/src/capi.cpp" \
    ${extra[@]+"${extra[@]}"} -o "$tmp"
# Rename into place, so a process loading it never sees half a file.
mv -f "$tmp" "$lib"
echo "Wrote $lib"
