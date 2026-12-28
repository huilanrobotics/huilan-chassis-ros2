# lifting_platform_ros — HUILAN Electric Lifting Platform ROS Driver

Serial ROS driver for **HUILAN ROBOT** motorized vertical lifting platforms mounted on AMR/UGV chassis (mobile manipulation, conveyor transfer, and variable-height inspection).

- **Official Website:** [huilanrobotics.com](https://huilanrobotics.com/)
- **Mobile Manipulator Integration Guide:** [Base + Lift + Arm Checklist](https://huilanrobotics.com/blog/mobile-manipulator-integration-checklist-base-lift-arm/)

## Node & Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `lifting_platform_port` | `string` | `/dev/ttyUSB0` | Serial device path (RS-232 / USB-UART) |
| `lifting_platform_baudrate` | `int` | `115200` | Serial baud rate (8N1) |
| `lifting_platform_log_display` | `bool` | `true` | Print driver status logs |
| `lifting_platform_original_display` | `bool` | `false` | Print raw parsed hex frames |

## Published Topics

| Topic | Message Type | Description |
|---|---|---|
| `/lifting_platform/state_info` | `lifting_platform_ros/state` | Platform operational & limit-switch state |
| `/lifting_platform/motion_info` | `lifting_platform_ros/motion` | Mode (`MODE_VELOCITY` / `MODE_POSITION`), target/actual speed (%), action state, target/actual height (mm) |
| `/lifting_platform/drive_error_1_info` | `std_msgs/UInt16` | Motor driver #1 fault bitmask |
| `/lifting_platform/drive_error_2_info` | `std_msgs/UInt16` | Motor driver #2 fault bitmask |
| `/lifting_platform/frame` | `lifting_platform_ros/frame` | Raw parsed protocol frames (`cmd_02_state`, `cmd_03_motion`, `cmd_04_error`) |

## Subscribed Topics

| Topic | Message Type | Description |
|---|---|---|
| `/lifting_platform/velocity_ctrl` | `std_msgs/Int8` | Velocity command percentage `-100..100` (>0 raise, <0 lower, 0 stop) |
| `/lifting_platform/position_ctrl` | `lifting_platform_ros/position_ctrl` | Closed-loop height target (mm) with velocity percentage |

## Quick Launch

```bash
roslaunch lifting_platform_ros lifting_platform_ros.launch
# Raise at 50% speed
rostopic pub -1 /lifting_platform/velocity_ctrl std_msgs/Int8 "data: 50"
```
