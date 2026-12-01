#!/usr/bin/env python3
"""左右ノードへ SDO upload を送り、1005h / 1006h / 1802h:02 / 1802h:05 を表示する。

can0 が up のマシンで、追加パッケージなしで実行する。

    python read_sync_sdo.py
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time

# 左は node 1（601 / 581）、右は node 2（602 / 582）。
NODES: tuple[tuple[str, int], ...] = (
    ("左", 1),
    ("右", 2),
)

# (index, subindex, 見出し)
OBJECTS: tuple[tuple[int, int, str], ...] = (
    (0x1005, 0x00, "1005h SYNC"),
    (0x1006, 0x00, "1006h 周期"),
    (0x1802, 0x02, "1802h:02 TPDO3"),
    (0x1802, 0x05, "1802h:05 TPDO3 タイマー"),
)

# 1005h。bit30 が 1 なら、そのノードが SYNC を出す。
SYNC_PRODUCER = 0x40000080
SYNC_CONSUMER = 0x00000080
SYNC_GENERATOR_BIT = 0x40000000

UPLOAD_REQUEST = 0x40
ABORT = 0x80

# Linux の can_frame。can_id、DLC、パディング 3 バイト、データ 8 バイト。
_CAN_FRAME = struct.Struct("=IB3x8s")
_CAN_FILTER = struct.Struct("=II")
# 標準データフレームだけ。0x20000000 はエラーフレーム用なのでマスクに入れない。
_SFF_DATA_MASK = 0xC00007FF


def upload_payload(index: int, subindex: int) -> bytes:
    """SDO upload 要求の 8 バイト。index はリトルエンディアン。"""
    return bytes(
        (
            UPLOAD_REQUEST,
            index & 0xFF,
            (index >> 8) & 0xFF,
            subindex & 0xFF,
            0,
            0,
            0,
            0,
        )
    )


def frame_text(cob_id: int, data: bytes) -> str:
    return f"{cob_id:03X}#{data.hex()}"


def data_bytes_text(payload: bytes) -> str:
    """応答の 5〜8 バイト目。"""
    return " ".join(f"{byte:02X}" for byte in payload[4:8])


def expedited_value(payload: bytes) -> tuple[int | None, str | None]:
    """upload 応答から値を取る。失敗時は理由を返す。"""
    if len(payload) < 8:
        return None, f"データが 8 バイト未満（{len(payload)}）"

    command = payload[0]
    if command == ABORT:
        code = int.from_bytes(payload[4:8], "little")
        return None, f"SDO abort 0x{code:08X}"

    # 010x xxxx が upload 応答。bit1 が expedited。
    if (command & 0xE0) != 0x40 or (command & 0x02) == 0:
        return None, f"値を取れない応答 command=0x{command:02X}"

    if command & 0x01:
        unused = (command >> 2) & 0x03
        size = 4 - unused
    else:
        size = 4
    return int.from_bytes(payload[4 : 4 + size], "little"), None


def describe_value(index: int, subindex: int, value: int) -> str:
    """オブジェクトごとの表示文。"""
    if index == 0x1005 and subindex == 0x00:
        return _describe_sync(value)
    if index == 0x1006 and subindex == 0x00:
        return _describe_period(value)
    if index == 0x1802 and subindex == 0x02:
        return _describe_transmission_type(value)
    if index == 0x1802 and subindex == 0x05:
        return _describe_event_timer(value)
    return f"0x{value:08X}"


def _describe_sync(value: int) -> str:
    text = f"0x{value:08X}"
    if value == SYNC_PRODUCER:
        return f"{text}  SYNC を出す側"
    if value == SYNC_CONSUMER:
        return f"{text}  SYNC を受ける側"
    if value & SYNC_GENERATOR_BIT:
        role = "SYNC を出す側"
    else:
        role = "SYNC を受ける側"
    return f"{text}  {role}  COB-ID=0x{value & 0x7FF:03X}"


def _describe_period(value: int) -> str:
    # 1006h の単位は µs。0 は周期送信しない。
    text = f"0x{value:08X}"
    if value == 0:
        return f"{text}  0 µs（送信しない）"
    return f"{text}  {value} µs（{value / 1000:g} ms）"


def _describe_event_timer(value: int) -> str:
    # 1802h:05 の単位は ms。0 はタイマーなし。
    if value == 0:
        return "0  タイマーなし"
    return f"{value} ms"


def _describe_transmission_type(value: int) -> str:
    # 1〜240 は、その回数の SYNC ごとに 1 回送る。
    if value == 1:
        return "1  SYNC 1 回ごとに送る"
    if 2 <= value <= 240:
        return f"{value}  SYNC {value} 回ごとに送る"
    if value == 0:
        return "0  同期・非周期"
    if value in (254, 255):
        return f"{value}  イベント送信"
    return str(value)


def can_frame(cob_id: int, data: bytes) -> bytes:
    """標準フレーム 1 つを Linux の can_frame にする。"""
    payload = data.ljust(8, b"\x00")[:8]
    return _CAN_FRAME.pack(cob_id & 0x7FF, min(len(data), 8), payload)


class CanSocket:
    """SocketCAN の RAW ソケット。0x581 と 0x582 だけを受け取る。"""

    def __init__(self, channel: str) -> None:
        if not hasattr(socket, "AF_CAN"):
            raise OSError("この Python は SocketCAN に対応していません")
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((channel,))
        filters = _CAN_FILTER.pack(0x581, _SFF_DATA_MASK) + _CAN_FILTER.pack(
            0x582, _SFF_DATA_MASK
        )
        self._sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)

    def send(self, cob_id: int, data: bytes) -> None:
        self._sock.send(can_frame(cob_id, data))

    def recv(self, timeout: float) -> tuple[int, bytes] | None:
        """(COB-ID, データ) を返す。時間切れは None。"""
        self._sock.settimeout(timeout)
        try:
            raw = self._sock.recv(_CAN_FRAME.size)
        except TimeoutError:
            return None
        if len(raw) < _CAN_FRAME.size:
            return (0, b"")
        can_id, dlc, data = _CAN_FRAME.unpack(raw)
        if can_id & ~0x7FF:
            return (0, b"")
        return can_id, data[: min(dlc, 8)]

    def close(self) -> None:
        self._sock.close()


def read_object(
    bus: CanSocket,
    node_id: int,
    index: int,
    subindex: int,
    timeout: float,
) -> bytes | None:
    """1 オブジェクトを読み、応答の 8 バイトを返す。タイムアウトは None。"""
    request_id = 0x600 + node_id
    response_id = 0x580 + node_id
    payload = upload_payload(index, subindex)
    bus.send(request_id, payload)
    print(f"    送信 {frame_text(request_id, payload)}", flush=True)

    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        received = bus.recv(remaining)
        if received is None:
            return None
        arbitration_id, data = received
        if arbitration_id != response_id or len(data) < 4:
            continue
        got_index = data[1] | (data[2] << 8)
        if got_index != index or data[3] != subindex:
            continue
        print(f"    受信 {frame_text(arbitration_id, data)}", flush=True)
        return data


def judgment_lines(values: dict[tuple[str, int, int], int]) -> list[str]:
    """1005h が 0x40000080 の側と、SYNC が無いときの 1802h:05 を文にする。"""
    producers = [
        name
        for name, _node_id in NODES
        if values.get((name, 0x1005, 0x00)) == SYNC_PRODUCER
    ]
    if producers:
        return [f"{name}が SYNC を出しています" for name in producers]

    if any((name, 0x1005, 0x00) not in values for name, _node_id in NODES):
        return ["1005h が揃っていないため、SYNC の出力は判定できない"]

    lines = ["SYNC は出ていません"]
    for name, _node_id in NODES:
        key = (name, 0x1802, 0x05)
        if key not in values:
            lines.append(f"{name}: 1802h:05 が読めていません")
            continue
        timer = values[key]
        if timer != 0:
            lines.append(f"{name}: TPDO3 はタイマーで送られています（1802h:05 = {timer} ms）")
            continue
        lines.append(f"{name}: 1802h:05 は 0")
    return lines


def open_bus(channel: str) -> CanSocket:
    """channel の SocketCAN を開く。"""
    return CanSocket(channel)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="左右ノードの 1005h / 1006h / 1802h:02 / 1802h:05 を SDO で読む"
    )
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--timeout", type=float, default=1.0, help="応答待ち（秒）")
    args = parser.parse_args(argv)

    try:
        bus = open_bus(args.channel)
    except OSError as exc:
        print(f"{args.channel} を開けません: {exc}", file=sys.stderr)
        return 1

    read_count = 0
    total = len(OBJECTS) * len(NODES)
    values: dict[tuple[str, int, int], int] = {}
    try:
        for index, subindex, title in OBJECTS:
            print(title, flush=True)
            for name, node_id in NODES:
                print(f"  {name}", flush=True)
                try:
                    payload = read_object(bus, node_id, index, subindex, args.timeout)
                except OSError as exc:
                    print(f"    送信失敗: {exc}", flush=True)
                    continue
                if payload is None:
                    print("    応答なし", flush=True)
                    continue
                value, error = expedited_value(payload)
                raw = data_bytes_text(payload)
                if error is not None or value is None:
                    print(f"    5〜8バイト目 {raw}  {error}", flush=True)
                    continue
                meaning = describe_value(index, subindex, value)
                print(f"    5〜8バイト目 {raw}  {meaning}", flush=True)
                values[(name, index, subindex)] = value
                read_count += 1
            print(flush=True)
    finally:
        bus.close()

    print("判定", flush=True)
    for line in judgment_lines(values):
        print(f"  {line}", flush=True)
    print(f"読めた: {read_count}/{total}", flush=True)
    return 0 if read_count == total else 1


if __name__ == "__main__":
    sys.exit(main())
