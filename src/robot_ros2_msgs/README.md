# robot_ros2_msgs — Shared ROS 2 Message Definitions

- **Supported Platform:** All HUILAN ROBOT Chassis Drivers (DT, GT, HT, MT, PT, BMS)
- **Interface:** ROS 2 rosidl message interfaces (.msg)
- **Product & Datasheet:** https://huilanrobotics.com/resources/ros2-sdk/
- **Full Documentation:** [Root README](../../README.md) · [ROS 2 SDK Guide](https://huilanrobotics.com/resources/ros2-sdk/) · [CAN 2.0B & UART Protocol Reference](https://huilanrobotics.com/resources/can-protocol-guide/)

## Build & Run

```bash
colcon build --packages-select robot_ros2_msgs
source install/setup.bash
colcon build --packages-select robot_ros2_msgs
```

See `launch/` for configurable node parameters and topic remappings, and `msg/` for package-specific message definitions.

## Support
- Website: https://huilanrobotics.com/
- Engineering Support: sales@huilanrobotics.com
