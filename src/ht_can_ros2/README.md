# ht_can_ros2 — HUILAN HT Series ROS 2 CAN Driver

- **Supported Platform:** HT-01 / HT-01 Mini / HT-02 (4WD / 4WS Omnidirectional)
- **Interface:** CAN 2.0B (500 kbps, Standard 11-bit Data Frame, Little-Endian)
- **Product & Datasheet:** https://huilanrobotics.com/products/ht-01/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs ht_can_ros2
source install/setup.bash
ros2 launch ht_can_ros2 ht_can_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
