# WAM teleop for ROS 2

The Zeus leader and SLAX follower exchange joint and gripper state on typed ROS 2 Humble topics. Barrett runs each arm's position controller, gravity compensation, and dynamics locally. A separate worker handles ROS communication. The leader joystick uses L1 to open and L2 to close the follower's Robotiq gripper.

This first phase covers teleoperation. The package is based on [amir-noohian/wam-teleop](https://github.com/amir-noohian/wam-teleop) and the hardware profiles in [amir-noohian/wam-teleop-data](https://github.com/amir-noohian/wam-teleop-data).

## Build the Docker image

From the workspace root, run:

```bash
./docker/build.sh
```

The build uses the local `wam-ros2-docker:coled` image, the BarrettCAN libBarrett sources in `/home/dylanmiller/libbarrett`, and the patched Robotiq sources in the sibling `libgripper/libgripper` directory. Set `WAM_BASE_IMAGE`, `LIBBARRETT_DIR`, or `LIBGRIPPER_DIR` if those locations differ. Use the BarrettCAN driver for these WAMs. The image provides ROS 2 Humble, the build tools, and the hardware libraries. Build the teleop package in the mounted workspace.

## Set up CAN and arm configuration

With both arm nodes stopped, run this on the host to load the PEAK PCI driver and configure **can1 for Zeus** and **can0 for SLAX**, both at 1 Mbit/s.

```bash
./src/wam_teleop/scripts/can_init_pci.sh
```

For a native ROS 2 launch, source `src/wam_teleop/scripts/setup_leader.sh` or `src/wam_teleop/scripts/setup_follower.sh` in the corresponding terminal. The scripts set `TELEOP_CONFIG_DIR` and `BARRETT_CONFIG_FILE` for that arm. The Docker launcher sources the same scripts from the mounted workspace. Verify the calibration and joystick and Robotiq device paths in [teleop_config.yaml](src/wam_teleop/config/teleop_config.yaml).

## Start the container

```bash
./docker/start.sh
```

This creates the `wam-teleop-ros2` container with host networking for SocketCAN and DDS, and maps the joystick and Robotiq device if they are present. Set `WAM_JOYSTICK_DEVICE` and `WAM_GRIPPER_DEVICE` to match custom paths in the YAML. The whole local workspace is mounted read-write at `/wam-teleop-ros2`. The container uses your host user ID so you can edit the mounted sources from either terminal. To replace a container made with the earlier setup, stop both arm nodes before running `docker stop wam-teleop-ros2` and `docker rm wam-teleop-ros2`, then run the start script.

Open a terminal in the container from the host.

```bash
docker exec -it wam-teleop-ros2 wam-teleop bash
```

Edit files on the host or in that shell. From `/wam-teleop-ros2` inside the container, build and source the package.

```bash
colcon build
source install/setup.bash
```

The Docker image configures Colcon to write `build/`, `install/`, and `log/` under `/wam-teleop-ros2`, alongside the source tree. Run `colcon test` and `colcon test-result --verbose` there to check the build. Rebuild after editing C++ code or message definitions, or after recreating the container.

Run the arm nodes in separate terminals on the host.

```bash
docker exec -it wam-teleop-ros2 wam-teleop leader
```

```bash
docker exec -it wam-teleop-ros2 wam-teleop follower
```

Use the usual pendant activation procedure. Press **l + Enter** in both terminals to move to the configured sync poses. Confirm both prompts to begin bilateral tracking. Press **l + Enter** on either side to unlink and hold position. A stale or unlinked peer disengages tracking and requires another operator confirmation. Press **x + Enter** to exit each node and put its pendant in Idle when prompted.

## ROS 2 topics

| Topic | Message | Publisher |
| --- | --- | --- |
| `/wam/leader/state` | `wam_teleop/msg/ArmState` | Leader joint state and gripper command |
| `/wam/follower/state` | `wam_teleop/msg/ArmState` | Follower joint state and gripper feedback |

The streams use best-effort delivery and keep the latest sample. Joint positions and velocities are in radians and radians per second. The message's sample timestamp is a local monotonic clock reading. Each receiver checks freshness using its own time since receipt.

```bash
docker exec -it wam-teleop-ros2 wam-teleop ros2 topic echo /wam/follower/state --qos-reliability best_effort
```

## Round-trip latency

Rebuild the package and restart both arm nodes together after updating the message definition. From a terminal that has sourced the package's install overlay, run this while both nodes are publishing.

```bash
ros2 run wam_teleop measure_latency --duration 10
```

Each arm echoes the latest peer timestamp in its outgoing state. The originating arm measures from its control-cycle sample to the return ROS callback using its own monotonic clock. The measurement includes both ROS 2 deliveries and the peer's control-loop scheduling. It works while both arms are unlinked and requires no clock synchronization. The command reports the count, minimum, median, 95th percentile, and maximum for each origin in milliseconds.
