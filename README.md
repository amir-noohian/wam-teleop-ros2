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

## Record a demonstration

Rebuild the package so `record_episode` is available. With the arm nodes publishing, run this in a third terminal.

```bash
docker exec -it wam-teleop-ros2 wam-teleop ros2 run wam_teleop record_episode --task pick_and_place
```

Press an unused joystick button once to assign it, then press it again to start recording. The next press stops and saves the episode. L1 and L2 are reserved for the gripper. Pass `--record-button` with the printed button index to skip assignment on later runs. Use `--joystick` for a different device path or `--duration 10` for a timed capture without a joystick. Ctrl+C saves the active episode and exits.

Episodes go under `src/wam_teleop/episodes/` by default when you launch the recorder from the workspace root. Pass `--output` to choose another directory. `state.csv` contains the follower’s joint state, tool pose, and gripper feedback, and its `t_ns` and `follower_jp_*` columns work with the DMP trainer in `wam-teleop-data`. `leader.csv` contains the leader’s state and gripper commands. Each arm’s `t_ns` is relative to its first recorded sample. Use `receive_t_ns` for a common recorder timeline or match the follower’s `echoed_sample_time_ns` to the leader’s `sample_time_ns` to identify an exact peer sample when both were captured.

Camera recording is optional. Add `--camera-topic /camera/image_raw/compressed` if a ROS camera node is already publishing JPEG `sensor_msgs/msg/CompressedImage` messages. The recorder saves images and a `frames.csv` index with the camera stamp and recorder-relative receive time.

### Use the FLIR camera inside Docker

Connect the USB camera before creating the container with `docker/start.sh`. The launcher mounts the host Spinnaker SDK from `/opt/spinnaker` read-only and passes through the connected FLIR USB devices. Set `WAM_SPINNAKER_DIR` if the SDK is installed elsewhere. Use `WAM_CONTAINER_NAME=wam-teleop-ros2-camera ./docker/start.sh` to create a second container alongside an existing one.

Build and source the package inside the camera-enabled container. Then run this from the workspace root in a Docker shell:

```bash
ros2 run wam_teleop flir_capture --list
ros2 run wam_teleop flir_capture auto | python3 src/wam_teleop/scripts/publish_flir.py
```

Start the recorder in another Docker shell with `--camera-topic /camera/image_raw/compressed`. Use the same `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` settings for the camera, recorder, and arm nodes. For two demonstrations, use the assigned joystick button to start and save the first episode, then repeat to save the second. If a USB reconnect changes the camera's device path, create a container with the updated mapping.

## Plot and replay a saved episode

From the workspace root on the host or in Docker, run:

```bash
python3 src/wam_teleop/visualizer/view.py
```

Open [localhost:8766](http://127.0.0.1:8766) in your browser. The viewer opens the latest saved episode and plots leader and follower joint position or velocity and the follower's gripper data on the recorder's shared time axis. Use the playback controls to scrub through the samples and view camera frames when present.

Pass an episode directory to open a specific recording. Use `--port 8767` if another viewer is using 8766. If you're viewing the workspace through remote VS Code, forward the viewer's port in the Ports panel.

## Train a follower DMP

From the workspace root in Docker, select a saved episode and train its seven follower joint trajectories.

```bash
cd src/wam_teleop
python3 -m policy.train_dmp episodes/EPISODE_ID \
  --output episodes/EPISODE_ID/follower_dmp.npz
```

The trainer uses the follower's sample timestamps and joint positions. The model stores the demonstrated start and goal, nominal duration, and basis weights. Use `--start` and `--end` in seconds to crop a single movement. Pass multiple episodes of the same movement to fit a shared model. The printed joint rollout RMSE is an offline fit against the training data.

## Run a follower DMP

Rebuild the package and stop any existing follower process. Source the rebuilt ROS 2 overlay in both Docker terminals. From the workspace root, start the follower in policy mode in one terminal:

```bash
source src/wam_teleop/scripts/setup_follower.sh
ROS_LOCALHOST_ONLY=1 ros2 run wam_teleop follower --ros-args -p policy_mode:=true
```

In the other terminal, start the policy with the model you trained:

```bash
cd src/wam_teleop
ROS_LOCALHOST_ONLY=1 python3 -m policy.run_policy episodes/EPISODE_ID/follower_dmp.npz
```

With the pendant Active, enter `g` in the follower terminal to move to the recorded start pose using Barrett's default motion settings. Once that move completes, enter `p` to arm and start the rollout. Enter `s` to disarm and hold position or `h` to disarm and move to Barrett's configured home pose. This mode uses the follower alone.

Python evaluates the DMP at 100 Hz and executes at one-quarter demonstration speed by default. The follower interpolates joint targets in the nominal 500 Hz control loop. It disarms and holds if targets time out or exceed the configured joint and tracking limits.

The `policy` section of `teleop_config.yaml` holds the follower safety limits, arming tolerances, and Python runner defaults. Python reads the package config or the config under `TELEOP_CONFIG_DIR` when set. Pass `--config` to select a file explicitly. The `--rate` and `--speed` options override the YAML defaults for one run. Restart the follower and runner to load edits. The policy controls the arm joints, and the gripper can be set before starting the rollout.

## Compare communication workers

The standard launch uses one worker per arm to publish state and run subscription callbacks. To use separate send and receive workers, restart both arm nodes with the startup parameter `split_transport` set to `true`.

```bash
docker exec -it wam-teleop-ros2 wam-teleop leader --ros-args -p split_transport:=true
docker exec -it wam-teleop-ros2 wam-teleop follower --ros-args -p split_transport:=true
```

Use the same round-trip latency command below for both modes. Each arm logs its transport mode at startup. Both modes use the same topics, QoS, and Barrett control loop.

## Round-trip latency

Rebuild the package and restart both arm nodes together after updating the message definition. From a terminal that has sourced the package's install overlay, run this while both nodes are publishing.

```bash
ros2 run wam_teleop measure_latency --duration 10
```

Each arm echoes the latest peer timestamp in its outgoing state. The originating arm measures from its control-cycle sample to the return ROS callback using its own monotonic clock. The measurement includes both ROS 2 deliveries and the peer's control-loop scheduling. It works while both arms are unlinked and requires no clock synchronization. The command reports the count, minimum, median, 95th percentile, and maximum for each origin in milliseconds.
