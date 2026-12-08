#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
joystick="${WAM_JOYSTICK_DEVICE:-/dev/input/js0}"
gripper="${WAM_GRIPPER_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"

args=(--detach --name wam-teleop-ros2 --network host
      --user "$(id -u):$(id -g)"
      --env HOME=/tmp
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
      --mount "type=bind,source=$workspace,target=/wam-teleop-ros2")
for device in "$joystick" "$gripper"; do
    if [[ -c "$device" ]]; then
        args+=(--device "$(realpath "$device"):$device" --group-add "$(stat -Lc %g "$device")")
    fi
done

exec docker run "${args[@]}" wam-teleop-ros2 sleep infinity
