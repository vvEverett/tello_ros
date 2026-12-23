#!/usr/bin/env bash
# Runs inside the ROS container: authors' nodes, stand-in pose source, recorder, authors' GUI, evaluation.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
export DEMO_OUT="${DEMO_OUT:-$(mktemp -d)}"
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 DISPLAY=:90
export ROS_HOME="${DEMO_OUT}/ros_home" ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
mkdir -p "${ROS_HOME}"

Xvfb "${DISPLAY}" -screen 0 1000x1000x24 -nolisten tcp > "${DEMO_OUT}/xvfb.log" 2>&1 &
XVFB=$!
roslaunch "${HERE}/ntu_headless.launch" net:="${NET}" scenario:="${SCENARIO}" seed:="${SEED}" \
    out:="${DEMO_OUT}" > "${DEMO_OUT}/nodes.log" 2>&1 &
LAUNCH=$!
until rosnode list 2> /dev/null | grep -q multi_tello_node; do sleep 0.5; done

echo "[demo] scenario=${SCENARIO} seed=${SEED}; flying N, T and U with the authors' GUI (fake drones, stand-in poses)"
timeout 420 python3 "${HERE}/drive_gui.py" > "${DEMO_OUT}/gui.log" 2>&1 || echo "[demo] GUI driver ended with code $?"
sleep 1
kill -INT "${LAUNCH}"
wait "${LAUNCH}" || true
kill "${XVFB}" || true
python3 "${HERE}/evaluate.py" "${DEMO_OUT}"
