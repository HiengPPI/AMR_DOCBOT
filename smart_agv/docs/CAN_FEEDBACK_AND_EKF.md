# Smart AGV | PCAN-USB feedback and EKF commissioning

24 December 2026 · Jetson Orin Nano Super · ROS 2 Humble · Differential drive

## 1. Establish that both VESCs are reporting

The Jetson showed only can0 (down) on the initial check. The selected adapter is PCAN-USB on can1. Connect the adapter and check the actual interface name before continuing.

```bash
lsusb | grep -iE 'peak|pcan'
ip -br link show type can
ip -details -statistics link show can1
```

If can1 is missing, confirm USB detection and the SocketCAN interface name. If it is DOWN or stopped, confirm both controllers' bitrate and the site CAN setup before changing the link. The driver expects 1 Mbit/s. An interface name alone does not identify an adapter.

On an already configured, active can1 bus with both VESCs broadcasting, observe traffic for five seconds. This command does not issue motor commands or change the link mode.

```bash
timeout 5s candump -L can1
```

| Expected extended ID | Driver assumption | Required evidence |
|---|---|---|
| 0000090A | Left VESC, ID 10 | Repeated 8-byte STATUS 1 frames |
| 0000090C | Right VESC, ID 12 | Repeated 8-byte STATUS 1 frames |

The IDs above come from the current driver, (9 shifted left 8 bits) plus controller ID. Verify actual controller settings. If the IDs differ, record the observed IDs. If one or both are missing, check STATUS 1 broadcasting, bitrate and link error counters. Record per-wheel timing and any dropouts. A stationary wheel can legitimately return zero RPM.

Do not start the differential motor driver for this initial check. Its dry run skips CAN reception and its hardware mode can transmit RPM commands. The current ROS wheel topic still needs a receive-only source for this stage.

## 2. Validate wheel measurements before fusion

[Current driver](../src/smart_agv/smart_agv/vesc_diff_drive.py) · [Measured dimensions](../src/smart_agv/config/robot_dimensions.yaml) · [Odometry](../src/smart_agv/smart_agv/wheel_odometry.py)

| Item | Driver | Measured or to verify |
|---|---|---|
| Radius | 0.060 m | 0.075 m |
| Track width | 0.400 m | 0.365 m |
| Pole pairs / gearing | 7 / 50:1 | Verify against hardware |
| Left / right direction | +1 / −1 | Verify forward motion gives positive speed for both |

Offline check using synthetic extended CAN frames with +2100 and −2100 electrical RPM produced 0.03770 m/s and zero yaw rate. The measured radius gives 0.04712 m/s at the same speed with the assumed gearing. The current speed estimate is 20% low. This was a software test without a physical bus.

Use a receive-only node to publish /wheel/velocity from fresh left and right samples. Match the existing layout [left rad/s, right rad/s, left m/s, right m/s, forward m/s, yaw rad/s]. Reject missing or stale pairs. Monitor timestamps and avoid publishing old samples as fresh. Use only one wheel feedback publisher. Correct the shared geometry and validate signs before live driving.

Check a stationary baseline, a measured straight run and an in-place turn under controlled conditions. Record measured distance and heading against /wheel/odom and note errors in both directions. The five existing wheel odometry tests passed. Physical calibration is pending.

## 3. Verify the Yesense IMU

With the existing display launch running, check the following from a sourced terminal.

```bash
ros2 topic hz /imu/data_raw
ros2 topic echo --once /imu/data_raw
ros2 run tf2_ros tf2_echo base_link imu_link
```

Stop each continuous check with Ctrl+C. Verify the physical mounting and its frame transform. Earlier stationary readings were mainly along negative sensor X while the current model assumes zero mounting angles. Check which sensor axis is vertical and which direction is forward. Gravity alone cannot determine yaw. Verify a left turn produces positive yaw rate in base_link after transformation. A live IMU icon is insufficient for axis calibration.

## 4. Prepare the local EKF

The ROS 2 Humble robot_localization package was absent on 24 December. A simulated package installation found an available candidate. Install it when preparing the filter environment.

```bash
sudo apt install ros-humble-robot-localization
source /opt/ros/humble/setup.bash
ros2 pkg prefix robot_localization
```

Proposed initial filter settings, pending data checks:

- Use two_d_mode with world_frame and odom_frame set to odom, and base_link_frame set to base_link.
- Fuse /wheel/odom forward velocity and wheel-derived yaw rate. Avoid double-counting pose integrated from the same wheels.
- Fuse /imu/data_raw angular velocity about the vertical axis using the verified sensor orientation. Leave absolute yaw and acceleration disabled during initial tests.
- Set the wheel odometry node's publish_tf parameter to false when the EKF publishes odom → base_link. The robot model owns base_link → imu_link. Avoid running the wheel demo or another odom broadcaster at the same time.
- Inspect /odometry/filtered, or remap it explicitly to /odom. Verify one transform authority, matching timestamps, plausible covariance, stationary drift, distance and heading error. Check behavior on dropped inputs. A filter can continue predicting during a sensor outage, so monitor input freshness separately.

No EKF launch or tuning has been deployed. Reference: [robot_localization Humble parameter template](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/params/ekf.yaml).
