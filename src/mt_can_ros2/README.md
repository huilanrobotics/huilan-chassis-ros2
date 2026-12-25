# mt_can_ros2 — HUILAN MT Series ROS 2 CAN Driver

- **Supported Platform:** MT-04 Pro (Ackermann Steering Chassis)
- **Interface:** CAN 2.0B (500 kbps, Standard 11-bit Data Frame, Little-Endian)
- **Product & Datasheet:** https://huilanrobotics.com/products/mt-04pro/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs mt_can_ros2
source install/setup.bash
ros2 launch mt_can_ros2 mt_can_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
