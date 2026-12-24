# Smart AGV — Wi-Fi control update 0.1.0

Target: Jetson Orin, Ubuntu 22.04, ROS 2 Humble. Use a private Wi-Fi LAN only (HTTP is not encrypted). No new web framework is required.

## 1. Extract and build

Keep your original workspace as a backup. Extract this ZIP in a separate directory (example: `~/agv_wifi_update`, so the workspace is `~/agv_wifi_update/smart_agv`). The ZIP contains source, not the old machine-specific build/install/log directories.

```bash
source /opt/ros/humble/setup.bash
cd ~/agv_wifi_update/smart_agv
colcon build --symlink-install --packages-select smart_agv
source install/setup.bash
```

If a dependency is missing, install the matching Humble packages and `python3-can` with apt. Your existing `~/ds4_ws` is separate and is needed only for PS4 mode. Do not source a broken `PPI_WS` overlay. In every new terminal source Humble and this new workspace. For PS4 mode, source `~/ds4_ws/install/setup.bash` before sourcing this workspace.

## 2. Browser test (motor power disabled)

```bash
ros2 run smart_agv web_control
```

Read the random access code printed in that terminal. In another terminal run `hostname -I`. Open `http://JETSON_IP:8080` on a phone/PC on the same Wi-Fi. Enter code, Connect, Enable control. Hold a direction, release to stop. Strafe left/right are separate from turning left/right.

In a second sourced terminal:

```bash
ros2 topic echo /cmd_vel_web
```

`linear.x`: forward/back; `linear.y`: left/right strafe; `angular.z`: CCW/CW. Limits: 0.30 m/s resultant translation, 0.50 rad/s rotation; nominal 20 Hz. Loss of accepted drive updates for 350 ms disarms the browser session; enable again. This is a software mechanism, not an emergency stop.

## 3. VESC integration — only after safe bench validation

Original motor driver only subscribed to `/raw_report`; it did not consume `/cmd_vel`. The updated `vesc_control` accepts an explicit `input_mode:=web` which subscribes only to `/cmd_vel_web`. Default `input_mode:=ps4` retains raw-report mapping. NEVER run two motor nodes or any other process sending motor commands to the same VESC IDs simultaneously. Stop original motor controller before starting this one.

Keep wheels lifted, physical emergency stop available and motor drive power isolated until ready. Verify your existing `can1` setup and bitrate (1 Mbps from original `can_setup.py`). Do not change your working CAN configuration unnecessarily. Verify VESC hardware timeout/stop settings and stopping behavior independently. If needed, your existing CAN manager is exposed as `ros2 run smart_agv can_setup` (requires your existing sudo permissions; it may take CAN down at exit). Start your existing 360-degree LiDAR driver; it must publish `/scan`. If using this new workspace for LiDAR too, build its source packages separately. Check:

```bash
ip -details link show can1
ros2 topic hz /scan
ros2 topic info /cmd_vel_web -v
```

With all other VESC command processes stopped:

```bash
ros2 run smart_agv vesc_control --ros-args -p input_mode:=web
```

Web mode requires a fresh full scan (at least 350 degrees, 500 ms timeout), at least one valid range and no valid point at or within 0.45 m of the LiDAR origin. It also requires a neutral velocity command after stale input, obstacle or CAN send failure. Release and hold again when clear. Missing/blocked scan prevents motion. A self-return may block motion; do not bypass the check to make the robot move. Validate scanner placement, coverage and stopping distances first. The simple range check is **not** certified collision protection and does not guarantee detection in blind areas or for invalid measurements. The original PS4 mode does not use this new scan gate. Web and PS4 now also have a 250 ms motor-side input timeout. Stop/disconnect behavior and wheel signs must be confirmed on your robot. Existing mecanum geometry, VESC IDs, gearing, pole pairs, wheel signs, and nominal CAN rate retained. ROS positive yaw is mapped back to the original internal yaw convention; verify actual turning direction with lifted wheels.

## 4. I/O topics

Four DI and four DO channels are generic ROS Bool interfaces because no actual I/O hardware node was supplied. They do NOT control physical GPIO/PLC/ODrive automatically.

* `/web_io/do1/set` through `/web_io/do4/set`: desired outputs
* `/web_io/do1/state` through `/web_io/do4/state`: physical feedback to be published by your I/O node
* `/web_io/di1/state` through `/web_io/di4/state`: physical input state to be published by your I/O node

```bash
ros2 topic echo /web_io/do1/set
# In a separate terminal, simulate one digital input:
ros2 topic pub --once /web_io/di1/state std_msgs/msg/Bool '{data: true}'
```

Output commands are accepted only with control enabled and zero requested velocity (not proof of actual mechanical standstill). Outputs are not automatically reset on disconnection. Use independently enforced hardware safe states and never use this generic I/O interface for safety functions. Input/feedback values are last received, not proof of live hardware.

## 5. Changes and validation

* `src/smart_agv/smart_agv/web_control.py`, `control_core.py`, `index.html`: added web server, command watchdog, browser dashboard.
* `vesc_controll.py`: added exclusive web input mode, scan inhibit and command timeout; preserved original motor constants and PS4 mode. Original source's `omega` inversion retained internally.
* `setup.py`, `package.xml`: fixed malformed concatenated console-script entries; exposed `web_control`, `vesc_control`, `ps4_controller`, `can_setup`, `test`; installed HTML asset; added runtime dependencies.
* `smart_agv_lidar`, `sllidar_ros2` and ds4drv source retained. No ROS DS4 package source was present in `src` of your archive; continue using your installed DS4 workspace.
* Tests: six standard-library control/HTTP tests and five mocked motor callback checks passed. Python and JS syntax checked. No ROS runtime, Jetson, CAN or physical hardware available here; build and physical validation are still required.

To repeat the control tests:

```bash
cd src/smart_agv
PYTHONPATH=. python3 -m unittest discover -s test -p test_web_control_logic.py -v
```
