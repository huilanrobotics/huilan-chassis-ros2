# pt_can_ros2 — HUILAN PT Series ROS 2 CAN Driver

- **Supported Platform:** PT-01 Pro / PT-03 (4WD Heavy-Duty Differential)
- **Interface:** CAN 2.0B (500 kbps, Standard 11-bit Data Frame, Little-Endian)
- **Product & Datasheet:** https://huilanrobotics.com/products/pt-01pro/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs pt_can_ros2
source install/setup.bash
ros2 launch pt_can_ros2 pt_can_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
