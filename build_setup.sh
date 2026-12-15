#!/usr/bin/env bash
# meta.json "build.setup": runs on Viam's cloud build machine before ./build.sh.
# The lidar-inertial odometry library (src/agibot_x2/lio/native) needs a C++ compiler and Eigen.
set -euo pipefail

if command -v "${CXX:-c++}" >/dev/null 2>&1 && [ -f /usr/include/eigen3/Eigen/Core ]; then
    echo "C++ compiler and Eigen present"
    exit 0
fi
sudo=""
if [ "$(id -u)" != "0" ]; then
    sudo="sudo"
fi
export DEBIAN_FRONTEND=noninteractive
$sudo apt-get update -qq
$sudo apt-get install -qy g++ libeigen3-dev
