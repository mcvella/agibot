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

# The X2 and D2 models need ROS 2 and the built AimDK workspace (aimdk_msgs) on PYTHONPATH.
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
# Robot firmware ships aimdk_msgs prebuilt, with no setup script: the X2 in its common prefix,
# the D2 Max in its interface prefix.
D2_FIRMWARE_PREFIX=/agibot/software/interface
if [ -z "$AIMDK_SETUP_FOUND" ]; then
    for prefix in ${AIMDK_FIRMWARE_PREFIX:+"$AIMDK_FIRMWARE_PREFIX"} /agibot/software/common "$D2_FIRMWARE_PREFIX"; do
        if [ -d "$prefix/share/aimdk_msgs" ]; then
            echo "loading aimdk_msgs from the robot firmware in $prefix" >&2
            export AMENT_PREFIX_PATH="$prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
            export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$prefix/lib"
            export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$prefix/local/lib/python3.10/dist-packages"
            AIMDK_SETUP_FOUND="$prefix"
            break
        fi
    done
fi
# On the D2 Max the messages also need the firmware's runtime libraries, and a ROS node only works
# with the robot's own DDS profile: without it, service calls fail with an invalid context.
if [ "$AIMDK_SETUP_FOUND" = "$D2_FIRMWARE_PREFIX" ]; then
    if [ -d /agibot/software/aimrte/lib ]; then
        export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}/agibot/software/aimrte/lib"
    fi
    D2_DDS_PROFILE=/agibot/software/entry/cfg/ros_dds_configuration.xml
    if [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] && [ -f "$D2_DDS_PROFILE" ]; then
        echo "using the robot's DDS profile $D2_DDS_PROFILE" >&2
        export FASTRTPS_DEFAULT_PROFILES_FILE="$D2_DDS_PROFILE"
    fi
fi
if [ -z "$AIMDK_SETUP_FOUND" ]; then
    echo "no AimDK workspace found (set AIMDK_SETUP or AIMDK_WS on the module); X2 and D2 models cannot import aimdk_msgs" >&2
fi

VENV="${VIAM_MODULE_DATA:-$MODULE_DIR}/venv"
PYTHON="${AGIBOT_PYTHON:-python3}"
STAMP="$VENV/.requirements"
if [ ! -x "$VENV/bin/python" ] || ! cmp -s requirements.txt "$STAMP"; then
    echo "creating virtualenv in $VENV" >&2
    # Some AgiBot computers (the G2's speech box) lack python3-venv's ensurepip. Their system
    # pip still works from a venv made without pip, since the venv sees the system packages.
    if ! "$PYTHON" -m venv --system-site-packages "$VENV" >&2; then
        echo "making the virtualenv without pip; using the system pip" >&2
        rm -rf "$VENV"
        "$PYTHON" -m venv --system-site-packages --without-pip "$VENV"
    fi
    "$VENV/bin/python" -m pip install -q --upgrade pip >&2
    "$VENV/bin/python" -m pip install -q -r requirements.txt >&2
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
