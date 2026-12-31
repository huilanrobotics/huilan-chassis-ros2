# Nav2 Humble Reference Examples (`examples/nav2`)

Ready-to-adapt ROS 2 Humble launch and parameter files matched to verified HUILAN chassis dimensions and topic names:

| File | Target Platform | Highlights |
| :--- | :--- | :--- |
| `dt_nav2_bridge.launch.py` | **DT-01 / DT-01 Pro** (`dt_can_ros2`) | Standard REP-105 remaps: `/dt/velocity_ctrl -> /cmd_vel`, `/dt/odom_info -> /odom`, `/dt/battery_state -> /battery_state` |
| `dt01pro_nav2_params.yaml` | **DT-01 Pro** (2WD Diff, `730 × 460 mm`) | Exact outer footprint, RegulatedPurePursuit, `velocity_timeout: 0.5 s` (< 800 ms chassis watchdog) |
| `mt04pro_ackermann_nav2_params.yaml` | **MT-04 Pro** (Ackermann, `1535 × 810 mm`) | `SmacPlannerHybrid` (Reeds-Shepp), `use_rotate_to_heading: false`, non-holonomic turning radius & footprint |

## Quick Launch (DT-01 Pro)

```bash
source /opt/ros/humble/setup.bash
source ~/huilan_ws/install/setup.bash

# Launch driver with standard /cmd_vel and /odom remappings
ros2 launch examples/nav2/dt_nav2_bridge.launch.py drive_type:=SDFZ
```

> **Note:** Always verify your calibrated `base_footprint -> base_link -> laser_link` static TF transforms (see [huilan-urdf-models](https://github.com/huilanrobotics/huilan-urdf-models)) and test with drive wheels elevated or at low speed (`0.2 m/s`) before running autonomous waypoints.
