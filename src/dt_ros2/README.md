# dt_ros2 — HUILAN DT Series ROS 2 UART / RS-232 Driver

- **Supported Platform:** DT-01 / DT-01 Pro (2WD Differential Drive)
- **Interface:** UART / RS-232 (115200 bps, 8N1, /dev/ttyUSB0)
- **Product & Datasheet:** https://huilanrobotics.com/products/dt-01pro/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs dt_ros2
source install/setup.bash
ros2 launch dt_ros2 dt_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
