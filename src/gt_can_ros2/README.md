# gt_can_ros2 — HUILAN GT Series ROS 2 CAN Driver

- **Supported Platform:** GT-01 / GT-01 Mini / GT-02 (Tracked All-Terrain UGV)
- **Interface:** CAN 2.0B (500 kbps, Standard 11-bit Data Frame, Little-Endian)
- **Product & Datasheet:** https://huilanrobotics.com/products/gt-01/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs gt_can_ros2
source install/setup.bash
ros2 launch gt_can_ros2 gt_can_ros2.launch.py
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
