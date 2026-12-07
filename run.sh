#!/usr/bin/env bash
# Entry point for viam-server. Loads the AgiBot GDK environment, makes a venv that
# can also see the GDK's system packages, and starts the module.
set -euo pipefail

cd "$(dirname "$0")"
MODULE_DIR="$(pwd)"

# The GDK's env.sh sets PYTHONPATH and LD_LIBRARY_PATH for agibot_gdk.
# Local deployment (on the G2) keeps it in ~agi/app, hybrid deployment (a PC) in ~/.cache/agibot/app.
for candidate in \
    "${AGIBOT_GDK_ENV:-}" \
    /home/agi/app/env.sh \
    "${HOME:-/root}/app/env.sh" \
    /home/agi/.cache/agibot/app/env.sh \
    "${HOME:-/root}/.cache/agibot/app/env.sh"; do
    if [ -n "$candidate" ] && [ -f "$candidate" ]; then
        echo "loading AgiBot GDK environment from $candidate" >&2
        pushd "$(dirname "$candidate")" > /dev/null
        set +eu
        # env.sh reads $1 as the GDK app directory; without an argument it would
        # see this script's own arguments (the module socket path).
        # shellcheck disable=SC1090
        source "$candidate" "$(pwd)"
        set -eu
        popd > /dev/null
        break
    fi
done

# The X2 models need ROS 2 and the built AimDK workspace (aimdk_msgs) on PYTHONPATH.
# Each is sourced only if it exists, so G2 machines without ROS are unaffected.
ROS_SETUP="${AIMDK_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
if [ -f "$ROS_SETUP" ]; then
    echo "loading ROS environment from $ROS_SETUP" >&2
    set +eu
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    set -eu
fi
# viam-server usually runs as root, so ~/aimdk is rarely where the workspace is.
# Use the first AimDK workspace found: $AIMDK_SETUP, $AIMDK_WS, then common places.
shopt -s nullglob
AIMDK_SETUP_CANDIDATES=(
    ${AIMDK_SETUP:+"$AIMDK_SETUP"}
    ${AIMDK_WS:+"$AIMDK_WS/install/local_setup.bash"}
    "${HOME:-/root}"/aimdk*/install/local_setup.bash
    /home/*/aimdk*/install/local_setup.bash
    /home/*/*/aimdk*/install/local_setup.bash
    /opt/aimdk*/install/local_setup.bash
    /opt/agibot*/aimdk*/install/local_setup.bash
    /agibot/*/aimdk*/install/local_setup.bash
)
shopt -u nullglob
export AIMDK_SETUP_CANDIDATES="${AIMDK_SETUP_CANDIDATES[*]:-}"
export AIMDK_SETUP_FOUND=""
for candidate in ${AIMDK_SETUP_CANDIDATES[@]+"${AIMDK_SETUP_CANDIDATES[@]}"}; do
    # Skip backup copies (aimdk.bak, aimdk.bak~, ...) unless named explicitly: they are
    # usually an older AimDK left by a firmware update and miss newer messages.
    case "$candidate" in
        *.bak*/* | *~/*)
            if [ "$candidate" != "${AIMDK_SETUP:-}" ]; then
                echo "skipping AimDK backup workspace $candidate" >&2
                continue
            fi
            ;;
    esac
    if [ -f "$candidate" ]; then
        echo "loading AimDK workspace from $candidate" >&2
        set +eu
        # shellcheck disable=SC1090
        source "$candidate"
        set -eu
        AIMDK_SETUP_FOUND="$candidate"
        break
    fi
done
# X2 firmware ships aimdk_msgs prebuilt in its common prefix, with no setup script.
AIMDK_FIRMWARE_PREFIX="${AIMDK_FIRMWARE_PREFIX:-/agibot/software/common}"
if [ -z "$AIMDK_SETUP_FOUND" ] && [ -d "$AIMDK_FIRMWARE_PREFIX/share/aimdk_msgs" ]; then
    echo "loading aimdk_msgs from the robot firmware in $AIMDK_FIRMWARE_PREFIX" >&2
    export AMENT_PREFIX_PATH="$AIMDK_FIRMWARE_PREFIX${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$AIMDK_FIRMWARE_PREFIX/lib"
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$AIMDK_FIRMWARE_PREFIX/local/lib/python3.10/dist-packages"
    AIMDK_SETUP_FOUND="$AIMDK_FIRMWARE_PREFIX"
fi
if [ -z "$AIMDK_SETUP_FOUND" ]; then
    echo "no AimDK workspace found (set AIMDK_SETUP or AIMDK_WS on the module); X2 models cannot import aimdk_msgs" >&2
fi

VENV="${VIAM_MODULE_DATA:-$MODULE_DIR}/venv"
PYTHON="${AGIBOT_PYTHON:-python3}"
STAMP="$VENV/.requirements"
if [ ! -x "$VENV/bin/python" ] || ! cmp -s requirements.txt "$STAMP"; then
    echo "creating virtualenv in $VENV" >&2
    "$PYTHON" -m venv --system-site-packages "$VENV"
    "$VENV/bin/pip" install -q --upgrade pip >&2
    "$VENV/bin/pip" install -q -r requirements.txt >&2
    cp requirements.txt "$STAMP"
fi

export PYTHONPATH="$MODULE_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
# The GDK's LD_LIBRARY_PATH carries an older libexpat than the system Python was
# built against, so parsing the URDFs (pyexpat) dies with "undefined symbol:
# XML_SetHashSalt16Bytes". Load the system libexpat first.
for expat in /lib/aarch64-linux-gnu/libexpat.so.1 /usr/lib/aarch64-linux-gnu/libexpat.so.1 \
    /lib/x86_64-linux-gnu/libexpat.so.1 /usr/lib/x86_64-linux-gnu/libexpat.so.1; do
    if [ -f "$expat" ]; then
        export LD_PRELOAD="$expat${LD_PRELOAD:+:$LD_PRELOAD}"
        break
    fi
done

exec "$VENV/bin/python" -m main "$@"
