# dali_bms_ros2 — Dali BMS ROS 2 Telemetry Driver

- **Supported Platform:** All HUILAN Chassis Equipped with Dali BMS
- **Interface:** UART / RS-232 (9600 bps, /dev/ttyUSB0)
- **Product & Datasheet:** https://huilanrobotics.com/resources/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs dali_bms_ros2
source install/setup.bash
ros2 launch dali_bms_ros2 dali_bms_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
