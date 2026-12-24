# Two AMRs on one Wi-Fi network

**Design proposal · 24 December 2026 · ROS 2 Humble**  
Scope assumes one Jetson per robot, a private site network and one operator PC. The PC can host the fleet service and browser together. No internet connection is required for normal operation. Addresses and domains below are examples. No deployed settings have changed.

## 1. Network layout

```text
     Operator browser on PC or tablet
                     |
             HTTPS / secure WebSocket
                     |
     Fleet service on PC · 192.168.110.10
     Login, robot selection, events, task queue
                     |
               Wi-Fi access point
             /                   \
    AMR-01 · .101             AMR-02 · .102
    Gateway · ID amr01        Gateway · ID amr02
    ROS domain 21             ROS domain 22
    Local motion control      Local motion control
    PCAN-USB → VESC pair      PCAN-USB → VESC pair
```

Use DHCP reservations after checking the site subnet and address availability. Each Jetson gateway initiates its own authenticated WSS connection to the fleet service on port 443. Give each robot a unique client certificate and bind its identity to a server-side allowlist. The fleet service rejects duplicate identities. The operator connects only to the fleet service. Use a robot VLAN or site firewall rules to restrict traffic to the required services.

| Setting | Robot 1 | Robot 2 |
|---|---|---|
| Robot ID / hostname | amr01 | amr02 |
| Example reserved address | 192.168.110.101 | 192.168.110.102 |
| ROS_DOMAIN_ID | 21 | 22 |
| ROS_LOCALHOST_ONLY | 1 | 1 |
| Local motor bus | PCAN-USB on can1 | PCAN-USB on can1 |
| Local sensor ports | Unit 1 USB IDs | Unit 2 USB IDs |

Set the two ROS environment variables for **every** local ROS process, including launch files, drivers, web node, gateways, services and diagnostics. Verify discovery after a restart. Each Jetson can retain the same local topic names and TF frame IDs. Separate domains prevent accidental cross-discovery. Authentication and encryption belong at the network boundary.

**Trade-off.** A laptop running ordinary RViz cannot discover either localhost-only graph directly. Keep RViz on each Jetson initially. Send the dashboard poses in the same versioned site map when localization is ready. For a future central RViz, selectively bridge telemetry and rewrite both topic and TF frame names. Do not bridge motor commands.

## 2. Responsibilities

| Location | Runs here |
|---|---|
| Operator browser | Two robot cards with link age, device activity, mode, controller owner, fault, job and pose. One clearly labeled joystick. Disable driving until the operator selects and claims a robot. |
| Fleet PC | HTTPS UI, operator accounts, robot registry, identity checks, control leases, event log and later task assignment and zone reservations. No direct CAN control. |
| Each Jetson | Sensor drivers, robot model, odometry, gateway, command selection, stop logic, VESC driver and later local EKF, localization and Nav2. Run robot services independently of the RViz window. |
| Each physical robot | Independent emergency stop, verified controller watchdog and local protective measures. Wi-Fi status and the dashboard cannot establish safe standstill. |

### Local motion path

```text
Fleet gateway → /cmd_vel_fleet ─┐
PS4 adapter   → /cmd_vel_ps4   ├→ single command selector → local motion checks → /cmd_vel
Local Nav2    → /cmd_vel_nav   ┘                                                   |
                                                                   vesc_diff_drive → can1
```

Only the last stage publishes to the differential driver's input. A local stop or fault overrides every source. Select one operating mode at a time. A mode change first clears the previous command and requires neutral input before enabling new control. In manual mode command one robot per operator. Two autonomous missions can run concurrently only after traffic coordination and physical validation.

## 3. Network messages

Proposed envelope for a joystick sample, shown at neutral. These fields are a design contract for the future gateway.

```json
{
  "type": "manual_velocity",
  "robot_id": "amr01",
  "session_id": "example-session",
  "lease_id": "example-lease",
  "seq": 132,
  "ttl_ms": 200,
  "linear_mps": 0.0,
  "angular_rad_s": 0.0
}
```

- **Telemetry** · Send device ages, faults, mode and link health at about 2 Hz. Send pose at 5 Hz when localized. Use explicit unknown states. Send raw scans only for on-demand diagnostics. Keep IMU, LiDAR processing, wheel feedback and motor commands local.
- **Manual** · Start with a 20 Hz held-input stream in simulation. Bind the lease to operator, robot and connection. Reject wrong targets, old sessions, replayed sequence numbers, out-of-range values and expired input. Keep only the newest sample. Use an agreed time base with bounded clock uncertainty or locally issued short-lived freshness tokens. A receive timeout alone misses delayed packets. Treat 200 ms as a simulation starting point and validate the complete stopping response.
- **Handover** · Release joystick → request stop on A → verify stop and revoke A's lease → explicitly claim B. On missing acknowledgement show unknown state and block handover pending verification. Reconnection requires a new session and neutral input. No motion replay.
- **Missions** · Send a unique task ID, robot ID, map version and named station. Track accepted, running, paused, completed, cancelled or failed. A duplicate task ID returns existing status. Use the local Nav2 action client once available.
- **Loss of connection** · On expired manual input, locally request stop and disarm. A separate local watchdog must cover a stalled gateway. For the first autonomous pilot, pause on fleet-link loss. Preserve occupied or uncertain zone reservations until positively cleared. Never infer that a lost robot vacated an aisle.

## 4. Project structure

```text
smart_agv/
  src/
    smart_agv/                     existing robot model, web control and motor nodes
    smart_agv_lidar/               existing front scan filter
    smart_agv_bringup/             proposed headless robot launch and profiles
      config/common.yaml
      config/amr01.yaml
      config/amr02.yaml
    smart_agv_gateway/             proposed per-robot WSS client and telemetry
    smart_agv_motion/              proposed selector and local checks
    smart_agv_navigation/          proposed localization, Nav2 and site maps
  fleet_server/                    proposed PC application, outside the ROS graph
    registry/                      robot IDs, roles and map versions
    api/                           connection, lease and task handling
    dashboard/                     two robot cards and one selected control view
    tests/                         cross-routing, disconnect and replay tests
```

Share the same software across both robots. Keep address, domain, sensor serial IDs, geometry calibration, VESC settings and identity unique to each profile. Keep certificate private keys outside version control. Load the environment before ROS initialization.

## 5. Changes specific to this workspace

1. [Display launch](../src/smart_agv/launch/display.launch.py) currently embeds one scanner USB ID. The [IMU configuration](../src/yesense_std_ros2/config/yesense_config.yaml) embeds another device ID. Parameterize each unit. Move drivers and filtering to a headless launch before continuous operation. The current display launch shuts them down with RViz.
2. [Web control](../src/smart_agv/smart_agv/web_control.py) currently binds to all interfaces on port 8080 and publishes /cmd_vel_web. The browser client header is not authentication. Restrict or disable direct access and prevent this UI from bypassing ownership. ROS_LOCALHOST_ONLY does not restrict the HTTP server.
3. [Differential driver](../src/smart_agv/smart_agv/vesc_diff_drive.py) consumes /cmd_vel. The [PS4 adapter](../src/smart_agv/smart_agv/PS4_Controller.py) currently publishes directly there. Move it behind selection before adding fleet control. Do not run the older mecanum controller on the same VESC bus.
4. Confirm each unit's PCAN-USB, bitrate, controller IDs, gearing and wheel signs. Robot 1's model uses 75 mm radius and 365 mm spacing. The driver still uses 60 and 400 mm. Resolve this discrepancy and verify actual stopping before powered fleet trials.
5. The front 180° scan excludes the rear document box. Rear coverage remains unverified. Keep autonomous reversing disabled until appropriate protection is validated. Use separate test areas before introducing a shared aisle.

## 6. Rollout and acceptance

| Stage | Evidence required before moving on |
|---|---|
| 1 · Monitoring | Two Jetsons report independently. Disconnect A and confirm only A shows stale. Verify sensor serial IDs and no remote ROS discovery. |
| 2 · Simulation | Replace motor output with a recorder. Commands for A appear only on A. Repeat for B. Wrong IDs, second operators, delayed frames and old sessions produce no motion output. |
| 3 · Fault tests | Interrupt Wi-Fi, stop the fleet service and restart a gateway. Verify local stop requests, no auto-resume and explicit reclaim after reconnect. |
| 4 · Physical commissioning | Validate each drive individually, including calibrated odometry, local stop response and emergency stops. Keep a record of measured stopping distance and command latency. |
| 5 · Shared missions | Verify common map alignment, station goals and a single-lane reservation. A waits while B occupies the aisle. If B disconnects inside, A stays outside. |

### References

- [ROS 2 Humble domain IDs](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Intermediate/About-Domain-ID.rst)
- [ROS 2 Humble environment configuration](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Beginner-CLI-Tools/Configuring-ROS2-Environment.rst)
- [OWASP API transport and authorization guidance](https://cheatsheetseries.owasp.org/cheatsheets/REST_Security_Cheat_Sheet.html)
