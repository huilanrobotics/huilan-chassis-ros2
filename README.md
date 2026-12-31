# HUILAN ROBOT — Official ROS 2 Mobile Robot Chassis Drivers

Official open-source **ROS 2** driver packages and shared message definitions for **HUILAN ROBOT** industrial mobile robot chassis (Differential Drive, Tracked UGV, Four-Wheel Steering / Omnidirectional, Four-Wheel Differential, Ackermann Steering, and Dali BMS).

- **Official Website:** [huilanrobotics.com](https://huilanrobotics.com/)
- **All 26 Robot Platforms:** [huilanrobotics.com/products/](https://huilanrobotics.com/products/)
- **Robot Technical Datasheets & CAD Drawings:** [huilanrobotics.com/resources/](https://huilanrobotics.com/resources/)
- **CAN 2.0B & UART Protocol Reference:** [huilanrobotics.com/resources/can-protocol-guide/](https://huilanrobotics.com/resources/can-protocol-guide/)
- **ROS 2 SDK Documentation:** [huilanrobotics.com/resources/ros2-sdk/](https://huilanrobotics.com/resources/ros2-sdk/)
- **OEM / Custom Hardware Inquiries:** [huilanrobotics.com/contact/](https://huilanrobotics.com/contact/) · `sales@huilanrobotics.com`

---

## Supported Chassis Series & ROS 2 Packages

| Package | Chassis Series | Drive Architecture | Interface | Default Launch File | Product Specs |
|---|---|---|---|---|---|
| `dt_can_ros2` | **DT-01 / DT-01 Pro** | 2WD Differential Drive | CAN 2.0B (500 kbps) | `dt_can_ros2.launch.py` | [DT-01](https://huilanrobotics.com/products/dt-01/) · [DT-01 Pro](https://huilanrobotics.com/products/dt-01pro/) |
| `dt_ros2` | **DT-01 / DT-01 Pro** | 2WD Differential Drive | UART / RS-232 (115200 bps) | `dt_ros2.launch.py` | [DT-01](https://huilanrobotics.com/products/dt-01/) · [DT-01 Pro](https://huilanrobotics.com/products/dt-01pro/) |
| `gt_can_ros2` | **GT-01 / GT-01 Mini / GT-02** | Tracked All-Terrain UGV | CAN 2.0B (500 kbps) | `gt_can_ros2.launch.py` | [GT-01](https://huilanrobotics.com/products/gt-01/) · [GT-01 Mini](https://huilanrobotics.com/products/gt-01mini/) |
| `ht_can_ros2` | **HT-01 / HT-01 Mini / HT-02** | 4WD / 4WS Omnidirectional | CAN 2.0B (500 kbps) | `ht_can_ros2.launch.py` | [HT-01](https://huilanrobotics.com/products/ht-01/) · [HT-01 Mini](https://huilanrobotics.com/products/ht-01mini/) |
| `mt_can_ros2` | **MT-04 Pro** | Ackermann Steering | CAN 2.0B (500 kbps) | `mt_can_ros2.launch.py` | [MT-04 Pro](https://huilanrobotics.com/products/mt-04pro/) |
| `pt_can_ros2` | **PT-01 Pro / PT-03** | 4WD Heavy-Duty Differential | CAN 2.0B (500 kbps) | `pt_can_ros2.launch.py` | [PT-01 Pro](https://huilanrobotics.com/products/pt-01pro/) · [PT-03](https://huilanrobotics.com/products/pt-03/) |
| `pt_ros2` | **PT-01 Pro / PT-03** | 4WD Heavy-Duty Differential | UART / RS-232 (115200 bps) | `pt_ros2.launch.py` | [PT-01 Pro](https://huilanrobotics.com/products/pt-01pro/) |
| `dali_bms_ros2` | **All Series (Dali BMS)** | Battery Management Telemetry | UART (9600 bps) | `dali_bms_ros2.launch.py` | [Resource Center](https://huilanrobotics.com/resources/) |
| `lifting_platform_ros` | **Electric Lifting Platform** | Vertical Lift Actuator (ROS) | UART / RS-232 (115200 bps) | `lifting_platform_ros.launch` | [Mobile Manipulation](https://huilanrobotics.com/applications/mobile-manipulation/) |
| `robot_ros2_msgs` | **Shared Messages** | Common Chassis & BMS `.msg` definitions | — | Required by all drivers | [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) |

> Looking for 3D URDF & STL simulation models (`DT-01`, `DT-01 Pro`, `HT-01 Mini`)? See our companion repository: [huilan-urdf-models](https://github.com/huilanrobotics/huilan-urdf-models).

---

## System Requirements

- **OS:** Ubuntu 20.04 / 22.04 LTS (`x86_64` or `aarch64` / ARM64 — prebuilt `libcontrolcan.so` libraries for x86 32/64-bit and ARM 32/64-bit are bundled in each CAN package)
- **ROS 2:** Foxy / Galactic / Humble (compatible with standard `colcon` CMake build)
- **Hardware Interface:**
  - **CAN packages:** USB-to-CAN adapter (`500 kbps`, Standard 11-bit Data Frame, Little-Endian)
  - **Serial packages:** USB-to-RS-232 / UART adapter (`/dev/ttyUSB0`, `115200 bps` 8N1 for chassis; `9600 bps` for Dali BMS)

---

## Quick Start (Build & Launch)

```bash
# 1. Create a ROS 2 workspace (or clone directly into your workspace)
mkdir -p ~/huilan_ws
cd ~/huilan_ws
git clone https://github.com/huilanrobotics/huilan-chassis-ros2.git .

# 2. Source your ROS 2 distribution (example: Humble)
source /opt/ros/humble/setup.bash

# 3. Build shared messages first, then your target chassis package
colcon build --packages-select robot_ros2_msgs
colcon build --packages-select dt_can_ros2   # or gt_can_ros2 / ht_can_ros2 / mt_can_ros2 / pt_can_ros2

# 4. Source workspace overlay
source install/setup.bash

# 5. Launch the chassis driver node
ros2 launch dt_can_ros2 dt_can_ros2.launch.py
```

For UART / serial drivers (`dt_ros2`, `pt_ros2`, `dali_bms_ros2`), grant serial port permissions before launching:

```bash
sudo chmod 666 /dev/ttyUSB0
ros2 launch dt_ros2 dt_ros2.launch.py
```

---

## Core ROS 2 Topics (Example: `dt_can_ros2`)

All series follow the same clean `/<series>/...` topic convention (`dt`, `gt`, `ht`, `mt`, `pt`) with full topic remapping support in every `launch/*.launch.py`:

### Subscribed Control Topics
| Topic | Function |
|---|---|
| `/<series>/velocity_ctrl` | Linear + angular velocity control (`mm/s`, `0.001 rad/s`; 800 ms watchdog auto-stop) |
| `/<series>/speed_ctrl` | Direct left/right wheel speed control (`dt`, `gt`, `pt`) |
| `/<series>/stop_ctrl` | Software emergency stop enable / release |
| `/<series>/auto_charge_ctrl` | Auto-docking mode (`0`: off, `1`: IR dock, `2`: LiDAR dock) |
| `/<series>/collision_clean` | Reset front/rear safety bumper collision latch |
| `/<series>/fault_clean` | Attempt motor driver fault reset |
| `/<series>/odom_clean` | Reset integrated wheel odometry |
| `/<series>/lamp_ctrl` | Front/work LED lighting control (`gt`, `mt`, `pt`) |

### Published Telemetry Topics
| Topic | Function |
|---|---|
| `/<series>/odom_info` | Integrated wheel odometry feedback (`dt_odom_enable: True`) |
| `/<series>/velocity_info` | Real-time chassis linear & angular velocity feedback (up to 50 Hz) |
| `/<series>/speed_info` | Individual wheel/track speed feedback |
| `/<series>/current_info` | Motor phase / drive current telemetry (`0.1 A`) |
| `/<series>/state_info` | Operating mode (RC / CAN / Idle), E-stop, bumper & system flags |
| `/<series>/battery_info` & `/<series>/battery_state` | Battery voltage (`0.1 V`), SoC (`%`), and BMS status |
| `/<series>/drive_*_error_info` | Per-driver hardware & encoder diagnostic bitmasks |
| `/<series>/remote_control_info` | Live RC transmitter joystick & switch channels |

---

## Safety Notes

1. **800 ms Watchdog Timeout:** When commanding velocity over CAN, the chassis automatically zeros speed if no new velocity frame arrives within `800 ms`.
2. **RC Override Priority:** Ensure the wireless remote controller mode switch is in the CAN/Host position (or powered off) before sending autonomous velocity commands.
3. **Bench Testing First:** Elevate drive wheels or test at low speed (`0.1 m/s`) before integrating with Nav2.

---

## Standalone SocketCAN Tools & Nav2 Examples (`v1.2.0`)

- **`tools/socketcan/`** — Zero-dependency Linux SocketCAN bring-up script (`bringup_can0.sh`) and Python 3 standard-library CAN 2.0B frame monitor & bench E-stop tester (`huilan_can_monitor.py`, matching exact `0x010`–`0x030` RX / `0x001` TX layouts in `dt_can_control.cpp`).
- **`examples/nav2/`** — ROS 2 Humble Nav2 topic-remap bridge (`dt_nav2_bridge.launch.py`, remapping `/dt/velocity_ctrl -> /cmd_vel` and `/dt/odom_info -> /odom`) plus calibrated reference YAML configs for **DT-01 Pro** (`dt01pro_nav2_params.yaml`) and **MT-04 Pro Ackermann** (`mt04pro_ackermann_nav2_params.yaml`).
- **`mt_can_ros2` fix (`v1.2.0`):** Fixed `/mt/lamp_ctrl` subscription handle overwrite in `src/mt_can_ros2/src/mt_can_control.cpp`.

---

## Documentation & Commercial Support

- **Datasheets & 2D/3D Drawings:** https://huilanrobotics.com/resources/
- **Full Download Archive (26 Models):** https://huilanrobotics.com/resources/downloads/
- **CAN 2.0B / UART Protocol & Power Pinout Guide:** https://huilanrobotics.com/resources/can-protocol-guide/
- **OEM / ODM Customization & Sample Orders:** https://huilanrobotics.com/custom-solutions/
- **Contact Engineering Team:** `sales@huilanrobotics.com` | WhatsApp `+86 183 0015 6714`

## License

Released under the **MIT License**. See [LICENSE](./LICENSE).

---

## Companion Repositories & Engineering Documentation

- **3D URDF & STL Chassis Models:** [huilan-urdf-models](https://github.com/huilanrobotics/huilan-urdf-models) (`DT-01`, `DT-01 Pro`, `HT-01 Mini`)
- **6-DOF Mobile Manipulator URDF & Python SDK:** [huilan-mobile-manipulator-ros2](https://github.com/huilanrobotics/huilan-mobile-manipulator-ros2) (`ZKF-150` arm + parallel gripper)
- **Industrial Fleet API Reference (MQTT / Modbus TCP / HTTP REST v2):** [huilanrobotics.com/resources/fleet-api-guide/](https://huilanrobotics.com/resources/fleet-api-guide/)
- **ROS 2 Humble & Nav2 CAN Bus Integration Guide:** [Read Tutorial](https://huilanrobotics.com/blog/ros2-humble-nav2-can-bus-robot-chassis-integration/)
- **ROS 2 Autonomous Driving Robot (Ackermann + LiDAR + RTK):** [Read Blueprint](https://huilanrobotics.com/blog/ros2-autonomous-driving-robot-ackermann-chassis/)
- **Outdoor Tracked Inspection UGV Selection Guide:** [Read Guide](https://huilanrobotics.com/blog/tracked-robot-chassis-outdoor-inspection-guide/)
- **AMR Battery Sizing & 24/7 Auto-Charging Guide:** [Read Guide](https://huilanrobotics.com/blog/amr-battery-sizing-runtime-calculation-24-7-operations/)
