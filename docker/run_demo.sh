#!/usr/bin/env bash
# Starts three fake Tello containers and the ROS container on an isolated (--internal) docker network.
# See the header of the Dockerfile for the options.
set -euo pipefail

IMAGE="${IMAGE:-osrr/vveverett__tello_ros:demo}"
NET="${SUBNET_PREFIX:-172.31.90}"
NAME="osrr_tello_$$"
SCENARIO="${SCENARIO:-nominal}"
SEED="${SEED:-1}"
# Optional docker resource limits, e.g. DRONE_LIMITS="--cpus=0.3 --memory=1g" ROS_LIMITS="--cpus=2.35 --memory=6g"
read -r -a DRONE_LIMITS <<< "${DRONE_LIMITS:-}"
read -r -a ROS_LIMITS <<< "${ROS_LIMITS:-}"
COMMON=(--rm --network "${NAME}" -e NVIDIA_VISIBLE_DEVICES=void)
DEMO=/catkin_ws/src/tello_ros/docker/demo

cleanup() {
    docker rm -f "${NAME}_d0" "${NAME}_d1" "${NAME}_d2" "${NAME}_ros" > /dev/null 2>&1 || true
    docker network rm "${NAME}" > /dev/null 2>&1 || true
}
trap cleanup EXIT

docker network create --internal --subnet "${NET}.0/24" "${NAME}" > /dev/null

# id : last byte of the address : video port (authors' ports) : start x, y (GUI "original position") : colour
SPECS=(0:10:11111:1.75:1.35:red 1:21:11118:-0.60:0.45:lime 2:22:11119:0.20:0.45:blue)
if [ "${SCENARIO}" = figure3 ]; then
    SPECS=(0:10:11111:-0.65:1.75:red 1:21:11118:0.43:0.60:lime 2:22:11119:0.37:-0.13:blue)
fi
for spec in "${SPECS[@]}"; do
    IFS=: read -r id host port x y colour <<< "${spec}"
    docker run -d "${COMMON[@]}" "${DRONE_LIMITS[@]}" --name "${NAME}_d${id}" --ip "${NET}.${host}" "${IMAGE}" \
        python3 "${DEMO}/fake_tello.py" --id "${id}" --video-port "${port}" --x "${x}" --y "${y}" \
        --colour "${colour}" --truth-host "${NET}.2" --seed "${SEED}" > /dev/null
done

MOUNT=()
if [ -n "${OUT:-}" ]; then
    MOUNT=(-v "$(realpath "${OUT}"):/out" -e DEMO_OUT=/out)
fi
docker run --init "${COMMON[@]}" "${ROS_LIMITS[@]}" --name "${NAME}_ros" --ip "${NET}.2" "${MOUNT[@]}" \
    -e SCENARIO="${SCENARIO}" -e SEED="${SEED}" -e NET="${NET}" "${IMAGE}"
