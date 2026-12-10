#!/usr/bin/env python3
"""側溝で止めるかどうかを 1 回送って終わる。

測距と判定はそのまま。無効のとき、止まっていれば解除する。

  送信 0x102  DLC 1
    byte0=0x02  有効
    byte0=0x03  無効

使い方（Raspberry Pi、can0 が 500 kbit/s で up 済み）:
  python3 ditch_stop.py on
  python3 ditch_stop.py off
  python3 ditch_stop.py off --channel can0

依存: pip install python-can
"""

from __future__ import annotations

import argparse
import sys
import time

CAN_ID = 0x102
CAN_ENABLE = 0x02
CAN_DISABLE = 0x03


def command_byte(enabled: bool) -> int:
    if enabled:
        return CAN_ENABLE
    return CAN_DISABLE


def open_bus(channel: str, bitrate: int):
    try:
        import can
    except ImportError:
        print("python-can がありません。pip install python-can", file=sys.stderr)
        return None
    try:
        return can.interface.Bus(
            channel=channel,
            interface="socketcan",
            bitrate=bitrate,
        )
    except Exception as exc:
        print(f"CAN を開けませんでした ({channel}): {exc}", file=sys.stderr)
        print(
            f"例: sudo ip link set {channel} up type can bitrate {bitrate}",
            file=sys.stderr,
        )
        return None


def send_stop_enabled(channel: str, bitrate: int, enabled: bool) -> int:
    bus = open_bus(channel, bitrate)
    if bus is None:
        return 1

    import can

    msg = can.Message(
        arbitration_id=CAN_ID,
        data=bytes((command_byte(enabled),)),
        is_extended_id=False,
    )
    try:
        bus.send(msg)
        time.sleep(0.05)
    except can.CanError as exc:
        print(f"送信に失敗しました: {exc}", file=sys.stderr)
        return 1
    finally:
        try:
            bus.shutdown()
        except Exception:
            pass
    word = "有効" if enabled else "無効"
    print(f"側溝停止を{word}にしました ({channel} 0x102 {command_byte(enabled):02X})", flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="側溝で止めるかを 1 回送る")
    parser.add_argument("state", choices=("on", "off"), help="on で止める。off では止めない")
    parser.add_argument("--channel", default="can0", help="SocketCAN のインターフェース（既定 can0）")
    parser.add_argument("--bitrate", type=int, default=500000, help="ビットレート（既定 500000）")
    args = parser.parse_args()
    return send_stop_enabled(args.channel, args.bitrate, args.state == "on")


if __name__ == "__main__":
    sys.exit(main())
