# Standalone Linux SocketCAN Bench Tools (`tools/socketcan`)

Zero-dependency Ubuntu / Linux bench diagnostic utilities for verifying 500 kbps CAN 2.0B (`ISO 11898-2`) wiring, frame timing, and software E-stop behavior **before** launching ROS 2 or Nav2.

## 1. Bring Up `can0` at 500 kbps (`txqueuelen=1000`)

Power off the chassis first and confirm **60 Ω** across `CAN_H` and `CAN_L` (both 120 Ω terminators installed). Then bring up `can0`:

```bash
chmod +x bringup_can0.sh
sudo ./bringup_can0.sh can0 500000 1000
```

## 2. Live Telemetry Decoder (Python 3 Standard Library Only)

Decodes the standard 11-bit Little-Endian CAN 2.0B frames implemented in `src/dt_can_ros2/src/dt_can_control.cpp`:
- `0x010`: Control mode, battery SoC (`%`), pack voltage (`0.1 V`), E-stop / bumper / RC / motor flags
- `0x011`: Real-time linear (`0.001 m/s`) and angular (`0.001 rad/s`) velocity
- `0x012`: Left / right wheel speed (`int16`)
- `0x013`: Left / right drive current (`0.1 A`)
- `0x020`: Auto-charge dock status
- `0x030`: Motor driver fault bitmasks

```bash
# Offline unit check (works on Linux, macOS, Windows)
python3 huilan_can_monitor.py --self-test

# Live 500 kbps CAN telemetry decode on Linux SocketCAN
python3 huilan_can_monitor.py --iface can0

# Bench software E-stop pulse test (elevate drive wheels first!)
python3 huilan_can_monitor.py --iface can0 --bench-estop-test
```
