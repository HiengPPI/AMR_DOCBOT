# Smart AGV | AMR development progress

**18 December 2026** · Jetson Orin Nano Super · ROS 2 Humble · Differential drive

The robot can display live LiDAR and IMU data in RViz2. The web dashboard monitors six ROS streams. Simulated wheel feedback moves the chassis and rotates the wheels. **The next milestone is to measure real wheel speed from both VESC controllers over PCAN-USB.** Autonomous driving has not been demonstrated.

## Milestones and evidence

| Area | Evidence | Remaining work |
|---|---|---|
| Robot model | The white chassis, two drive wheels, two casters and sensor frames are visible in RViz2. The eight-link URDF passed validation on 18 December. | Measure sensor offsets and mounting angles on the assembled robot. |
| LiDAR | Earlier live tests measured about 10 Hz on both `/scan` and `/scan_180`. The filter masks points behind the scanner to exclude the document box. | Check scan alignment against known targets. The front scan provides no rear coverage. |
| Yesense IMU | Earlier live tests measured about 100 Hz on `/imu/data_raw`. RViz receives orientation via `/pose_geo`. | Verify axes and yaw direction. Earlier stationary readings placed most gravity on negative X, while the model assumes zero mounting rotation. |
| Startup | A second display launch was blocked. Two consecutive sensor restarts succeeded. Closing RViz stopped the launch and released the lock. | Repeat a cold boot and test USB disconnect and recovery. Stable device IDs alone do not reopen a disconnected port. |
| Dashboard | Browser and HTTP tests covered live activity, stale messages and control sessions. The six indicators track raw scan, front scan, IMU, VESC, wheels and odometry. | Activity indicates recent messages only. Simulated messages can also activate indicators. |
| Wheel odometry | Simulated forward, reverse and turning motion reached RViz. Tests covered straight travel, rotation, arcs, independent wheels and feedback gaps. | Validate physical distance and heading against measured references. |
| Motor integration | A differential driver exists. On 18 December the Jetson listed only `can0`, down. The selected PCAN-USB interface `can1` was absent. | Restore CAN access, verify both VESC streams and correct geometry before powered motion tests. |
| Autonomy | Nav2 bringup, AMCL and SLAM Toolbox are installed in the Humble environment. | Sensor fusion, mapping, localization, navigation and mission execution remain unverified. No project map or navigation configuration was found. |

## Next milestone — receive both wheel speeds

1. **Identify the bus.** Connect the selected PCAN-USB adapter and confirm its SocketCAN interface. Verify the configured 1 Mbit/s, VESC IDs 10 and 12, 7 pole pairs and 50:1 gearing against the hardware.
2. **Read feedback without issuing commands.** Confirm STATUS 1 frames from both controllers. The current driver's dry run skips CAN reads. Its hardware mode can transmit RPM commands. Use a receive-only diagnostic path for initial feedback verification.
3. **Reconcile geometry.** Use the measured wheel dimensions consistently for command conversion and odometry. The wheel demo already reads the worksheet.
4. **Validate the feedback chain.** Check left and right direction, timestamps, loss of feedback and recovery. Record a stationary baseline and compare measured travel and turning angle with odometry before tuning fusion.

| Dimension | Robot model | Differential driver |
|---|---:|---:|
| Wheel radius | 75 mm | 60 mm |
| Wheel center separation | 365 mm | 400 mm |

**Acceptance evidence** — A recorded sample from each controller, verified wheel directions and units, matching real wheel motion in RViz, and measured distance and heading errors. Document the conditions for each test.

## Before autonomous operation

- **Control routing.** The browser publishes `/cmd_vel_web` by default. The differential driver listens on `/cmd_vel`. Define a single command selection path for manual and autonomous modes. The older mecanum controller uses different wheel kinematics.
- **Access and I/O.** The HTTP handler checks client headers but has no access-code authentication. The older Wi-Fi README describes an obsolete token workflow. A queued output and a later movement request can still be published in one cycle.
- **Motion protection.** The differential driver has no scan subscription. Validate stopping behavior, communication loss, independent emergency stopping and rear coverage before autonomous movement.
- **Localization.** Calibrate the IMU and wheel measurements, then configure fusion with one publisher for `odom → base_link`. Verify a saved map and localization before testing Nav2 goals and station missions.

## Test record · 18 December 2026

**17 of 17 targeted tests passed.** Seven cover web control and HTTP, five cover wheel odometry, and five use the legacy mecanum motor mock. The mock does not validate the two-wheel VESC driver. The saved URDF matched the generated static model. The moving model has two continuous wheel joints. Sensor rates above come from earlier physical tests. No drive motors were started for this report.

To reproduce the targeted checks from the package directory:

```bash
cd ~/agv_wifi_update/smart_agv/src/smart_agv
source /opt/ros/humble/setup.bash
python3 -B -m unittest discover -s test -p 'test_w*.py' -v
check_urdf urdf/smart_agv.urdf
```

## Project references

[Dimensions](src/smart_agv/config/robot_dimensions.yaml) · [Display launch](src/smart_agv/launch/display.launch.py) · [Wheel demo](src/smart_agv/launch/wheels.launch.py) · [Odometry](src/smart_agv/smart_agv/wheel_odometry.py) · [VESC driver](src/smart_agv/smart_agv/vesc_diff_drive.py) · [Web server](src/smart_agv/smart_agv/web_control.py) · [Scan filter](src/smart_agv_lidar/smart_agv_lidar/lidar_filter.py)
