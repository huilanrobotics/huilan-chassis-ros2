#!/usr/bin/env python3
"""
HUILAN ROBOT — Standalone Linux SocketCAN Telemetry Monitor & Bench Watchdog Tester
Zero external dependencies (Python 3 standard library socket.AF_CAN on Linux).

Matches the exact 11-bit standard CAN 2.0B (500 kbps, Little-Endian) frame definitions
in `src/dt_can_ros2/src/dt_can_control.cpp`:
  - RX 0x010: Chassis state, battery SoC (%), pack voltage (0.1 V), E-stop / bumper / fault flags
  - RX 0x011: Real-time linear (0.001 m/s) & angular (0.001 rad/s) velocity
  - RX 0x012: Left / right wheel speed (int16)
  - RX 0x013: Left / right motor current (0.1 A)
  - RX 0x020: Auto-charge dock status
  - RX 0x030: Motor driver fault bitmasks
  - TX 0x001: Velocity command (subcmd 0x01), Software E-stop (subcmd 0x0F)

Usage:
  python3 huilan_can_monitor.py --iface can0
  python3 huilan_can_monitor.py --iface can0 --bench-estop-test
  python3 huilan_can_monitor.py --self-test
"""

import argparse
import socket
import struct
import sys
import time
from typing import Dict, Any, Tuple

CAN_FRAME_FMT = "<IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)


def decode_frame(can_id: int, data: bytes) -> Dict[str, Any]:
    """Decode an 8-byte HUILAN DT-series standard CAN 2.0B telemetry frame."""
    if len(data) < 8:
        data = data.ljust(8, b"\x00")

    if can_id == 0x010:
        control_mode = data[0]
        battery_pct = data[1]
        voltage_v = round(struct.unpack_from("<H", data, 2)[0] * 0.1, 1)
        sys_flags = struct.unpack_from("<H", data, 4)[0]
        drv_flags = struct.unpack_from("<H", data, 6)[0]
        return {
            "type": "chassis_state",
            "control_mode": control_mode,
            "battery_percent": battery_pct,
            "battery_voltage_v": voltage_v,
            "estop_button": bool((sys_flags >> 0) & 1),
            "rc_stop": bool((sys_flags >> 1) & 1),
            "software_stop": bool((sys_flags >> 2) & 1),
            "rc_online": not bool((sys_flags >> 3) & 1),
            "front_bumper": bool((sys_flags >> 4) & 1),
            "rear_bumper": bool((sys_flags >> 5) & 1),
            "auto_charge_en": bool((sys_flags >> 6) & 1),
            "motor_online": not bool((drv_flags >> 0) & 1),
            "motor_error": bool((drv_flags >> 1) & 1),
        }

    if can_id == 0x011:
        lin_raw, ang_raw = struct.unpack_from("<hh", data, 0)
        return {
            "type": "velocity",
            "linear_mps": round(lin_raw * 0.001, 3),
            "angular_radps": round(ang_raw * 0.001, 3),
        }

    if can_id == 0x012:
        left_spd, right_spd = struct.unpack_from("<hh", data, 0)
        return {"type": "wheel_speed", "left": left_spd, "right": right_spd}

    if can_id == 0x013:
        left_i, right_i = struct.unpack_from("<hh", data, 0)
        return {
            "type": "motor_current",
            "left_a": round(left_i * 0.1, 1),
            "right_a": round(right_i * 0.1, 1),
        }

    if can_id == 0x020:
        return {
            "type": "auto_charge",
            "dock_online": not bool(data[0]),
            "state": data[1],
            "limit_switch": bool((data[2] >> 0) & 1),
            "relays": bool((data[2] >> 1) & 1),
            "voltage_ok": bool((data[2] >> 2) & 1),
            "infrared": data[3],
        }

    if can_id == 0x030:
        left_err, right_err = struct.unpack_from("<HH", data, 0)
        return {
            "type": "drive_error",
            "left_mask": f"0x{left_err:04X}",
            "right_mask": f"0x{right_err:04X}",
        }

    return {"type": "raw", "can_id": f"0x{can_id:03X}", "hex": data.hex(" ").upper()}


def encode_velocity_cmd(linear_mps: float, angular_radps: float) -> Tuple[int, bytes]:
    """Encode TX 0x001 velocity command frame (subcmd 0x01, int16 mm/s & mrad/s LE)."""
    lin_mm = max(-32768, min(32767, int(round(linear_mps * 1000.0))))
    ang_mrad = max(-32768, min(32767, int(round(angular_radps * 1000.0))))
    payload = struct.pack("<BBhhH", 0x01, 0x00, lin_mm, ang_mrad, 0x0000)
    return 0x001, payload


def encode_software_estop(enable: bool) -> Tuple[int, bytes]:
    """Encode TX 0x001 software emergency-stop frame (subcmd 0x0F)."""
    payload = struct.pack("<BBBBBBBB", 0x0F, 0x00, 1 if enable else 0, 0, 0, 0, 0, 0)
    return 0x001, payload


def run_self_test() -> None:
    """Verify frame encoder/decoder bit layouts offline (runs on Linux/macOS/Windows)."""
    state_bytes = bytes([0x02, 85, 0x0E, 0x02, 0x00, 0x00, 0x00, 0x00])  # 52.6 V, 85%, RC online
    decoded = decode_frame(0x010, state_bytes)
    assert decoded["battery_percent"] == 85, decoded
    assert decoded["battery_voltage_v"] == 52.6, decoded
    assert decoded["rc_online"] is True and decoded["estop_button"] is False, decoded

    vel_bytes = struct.pack("<hhHH", 500, -250, 0, 0)
    vdec = decode_frame(0x011, vel_bytes)
    assert vdec["linear_mps"] == 0.5 and vdec["angular_radps"] == -0.25, vdec

    tx_id, tx_data = encode_velocity_cmd(0.25, -0.10)
    assert tx_id == 0x001 and tx_data == bytes([0x01, 0x00, 0xFA, 0x00, 0x9C, 0xFF, 0x00, 0x00]), tx_data.hex()

    es_id, es_data = encode_software_estop(True)
    assert es_id == 0x001 and es_data[0] == 0x0F and es_data[2] == 0x01
    print("[PASS] HUILAN CAN 2.0B frame encode/decode self-test passed.")


def open_socketcan(iface: str) -> socket.socket:
    if not hasattr(socket, "AF_CAN"):
        raise RuntimeError("Linux SocketCAN (AF_CAN) is only supported on Linux.")
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    sock.settimeout(1.0)
    return sock


def main() -> int:
    parser = argparse.ArgumentParser(description="HUILAN ROBOT SocketCAN Monitor & Bench Tester")
    parser.add_argument("--iface", default="can0", help="SocketCAN interface name (default: can0)")
    parser.add_argument("--bench-estop-test", action="store_true",
                        help="Engage software E-stop, wait 1s, then release (wheels elevated)")
    parser.add_argument("--self-test", action="store_true",
                        help="Run offline frame encode/decode unit test and exit")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return 0

    sock = open_socketcan(args.iface)
    print(f"[HUILAN] Listening on {args.iface} (500 kbps CAN 2.0B). Press Ctrl+C to exit.")

    if args.bench_estop_test:
        cid, payload = encode_software_estop(True)
        sock.send(struct.pack(CAN_FRAME_FMT, cid, len(payload), payload))
        print("[HUILAN] Sent Software E-Stop ENABLE (0x001: 0F 00 01 ...)")
        time.sleep(1.0)
        cid, payload = encode_software_estop(False)
        sock.send(struct.pack(CAN_FRAME_FMT, cid, len(payload), payload))
        print("[HUILAN] Sent Software E-Stop RELEASE (0x001: 0F 00 00 ...)")

    try:
        while True:
            try:
                raw = sock.recv(CAN_FRAME_SIZE)
            except socket.timeout:
                continue
            can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
            can_id &= 0x7FF  # 11-bit standard ID
            parsed = decode_frame(can_id, data[:dlc])
            if parsed["type"] != "raw":
                print(f"[{time.strftime('%H:%M:%S')}] 0x{can_id:03X} {parsed}")
    except KeyboardInterrupt:
        print("\n[HUILAN] Stopped.")
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
