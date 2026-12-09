#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
container_name="${WAM_CONTAINER_NAME:-wam-teleop-ros2}"
joystick="${WAM_JOYSTICK_DEVICE:-/dev/input/js0}"
gripper="${WAM_GRIPPER_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"
spinnaker_dir="${WAM_SPINNAKER_DIR:-/opt/spinnaker}"

args=(--detach --name "$container_name" --network host
      --user "$(id -u):$(id -g)"
      --env HOME=/tmp
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
      --mount "type=bind,source=$workspace,target=/wam-teleop-ros2")
devices=("$joystick" "$gripper")
if [[ -f "$spinnaker_dir/include/Spinnaker.h" && -e "$spinnaker_dir/lib/libSpinnaker.so" ]]; then
    args+=(--mount "type=bind,source=$(realpath "$spinnaker_dir"),target=/opt/spinnaker,readonly")
    for usb in /sys/bus/usb/devices/*; do
        [[ -r "$usb/idVendor" && -r "$usb/busnum" && -r "$usb/devnum" ]] || continue
        case "$(< "$usb/idVendor")" in
            1e10|1724)
                printf -v camera_device '/dev/bus/usb/%03d/%03d' "$(< "$usb/busnum")" "$(< "$usb/devnum")"
                devices+=("$camera_device")
                ;;
        esac
    done
fi

for device in "${devices[@]}"; do
    if [[ -c "$device" ]]; then
        args+=(--device "$(realpath "$device"):$device" --group-add "$(stat -Lc %g "$device")")
    fi
done

exec docker run "${args[@]}" wam-teleop-ros2 sleep infinity
