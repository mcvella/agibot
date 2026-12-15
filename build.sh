#!/usr/bin/env bash
# Packages the module for the Viam registry. The module runs from source with a
# venv made on the robot (see run.sh), because agibot_gdk is a native extension
# for the robot's own Python.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p dist
# The lidar-inertial odometry library (src/agibot_x2/lio), compiled for this platform.
src/agibot_x2/lio/native/build.sh
# run.sh is kept non-executable in git: the cloud builder treats an executable
# entrypoint as already built and would skip this script.
chmod +x run.sh
tar -czf dist/archive.tar.gz --exclude='__pycache__' run.sh requirements.txt meta.json src third_party
