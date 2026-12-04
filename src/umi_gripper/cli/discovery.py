"""Discover attached servos and display the shared selection menu."""

import argparse
import os
from collections.abc import Iterable
from pathlib import Path

from ..session import _maintenance_port, _PortBusy

DEFAULT_BAUDRATES = (1_000_000, 500_000, 250_000, 115_200, 57_600, 38_400)
_SKIPPED_USB_VIDS = frozenset({0x2C7C})  # Quectel 4G/5G modem ports (e.g. RM520N-GL)
_PREFERRED_USB_VIDS = frozenset({0x1A86, 0x0403, 0x10C4, 0x067B, 0x2E8A, 0x2341})
_SERIAL_BY_ID_DIR = Path("/dev/serial/by-id")


def preferred_serial_path(device: str, *, by_id_dir: Path | None = None) -> str:
    """Prefer a stable ``/dev/serial/by-id/...`` symlink targeting ``device`` when present."""
    search_dir = _SERIAL_BY_ID_DIR if by_id_dir is None else by_id_dir
    if os.name == "nt" or not search_dir.is_dir():
        return device
    target = os.path.realpath(device)
    try:
        entries = sorted(search_dir.iterdir(), key=lambda entry: entry.name)
    except OSError:
        return device
    for entry in entries:
        if entry.is_symlink() and os.path.realpath(entry) == target:
            return str(entry)
    return device


def add_discovery_arguments(parser: argparse.ArgumentParser) -> None:
    """Register shared port/baudrate discovery options on a CLI parser."""
    parser.add_argument(
        "--port",
        action="append",
        dest="ports",
        help="指定要扫描的串口路径（可多次指定），跳过自动枚举",
    )
    parser.add_argument(
        "--baudrate",
        action="append",
        dest="baudrates",
        type=int,
        help="指定要扫描的波特率（可多次指定），默认依次尝试常用速率",
    )
    parser.add_argument(
        "--all-ports",
        action="store_true",
        help="扫描所有系统串口（包括默认跳过的非舵机串口，如无线网卡）",
    )


def _port_priority(info) -> tuple[int, str]:
    device = info.device
    vid = getattr(info, "vid", None)
    if "ttyACM" in device:
        return (0, device)
    if vid in _PREFERRED_USB_VIDS:
        return (1, device)
    return (2, device)


def _select_devices(ports: Iterable[str] | None, *, include_all_ports: bool) -> list[str]:
    if ports:
        return list(dict.fromkeys(ports))
    from serial.tools import list_ports

    infos = list(list_ports.comports())
    if not include_all_ports:
        filtered = []
        for info in infos:
            vid = getattr(info, "vid", None)
            if vid in _SKIPPED_USB_VIDS:
                desc = getattr(info, "description", None) or f"VID=0x{vid:04X}"
                print(f"跳过 {info.device}（已识别为非舵机设备：{desc}；如需扫描请加 --all-ports）。")
                continue
            filtered.append(info)
        infos = filtered
    infos.sort(key=_port_priority)
    return [info.device for info in infos]


def discover_servos(
    baudrates: tuple[int, ...] = DEFAULT_BAUDRATES,
    *,
    ports: Iterable[str] | None = None,
    include_all_ports: bool = False,
) -> list[dict]:
    if not baudrates:
        return []

    found = []
    for device in _select_devices(ports, include_all_ports=include_all_ports):
        print(f"正在扫描 {device} ...")
        try:
            with _maintenance_port(device) as port:
                found.extend(_scan_port(port, device, baudrates))
        except _PortBusy:
            print(f"跳过 {device}：串口正被当前进程占用。")
            continue
    return found


def _scan_port(port: str, device: str, baudrates: tuple[int, ...]) -> list[dict]:
    from scservo_sdk import COMM_SUCCESS, PortHandler, sms_sts

    handler = PortHandler(port)
    try:
        opened = handler.openPort()
    except Exception:
        print(f"跳过 {device}：无法打开串口（请检查 dialout 权限或设备占用）。")
        return []
    if not opened:
        print(f"跳过 {device}：无法打开串口（请检查 dialout 权限或设备占用）。")
        return []
    stable_port = preferred_serial_path(device)
    found = []
    try:
        packet = sms_sts(handler)
        for baudrate in baudrates:
            if not handler.setBaudRate(baudrate):
                continue
            for sid in range(254):
                model, result, error = packet.ping(sid)
                if result == COMM_SUCCESS and not error:
                    found.append({"port": stable_port, "servo_id": sid, "baudrate": baudrate, "model": model})
            if found:
                break
    finally:
        handler.closePort()
    return found


def choose_servo_number(candidates: list[dict], *, allow_empty: bool = False) -> int | None:
    """Return a displayed number, 0 for an empty slot, or None for quit."""
    if allow_empty:
        print("  选项 0 | 留空这个通道")
    for number, item in enumerate(candidates, 1):
        print(f"  选项 {number} | 舵机 ID {item['servo_id']} | {item['port']} | {item['baudrate']} baud")
    minimum = 0 if allow_empty else 1
    while True:
        answer = input("输入「选项」后的数字（如 1），按 Enter 确认，q 退出 > ").strip().lower()
        if answer == "q":
            return None
        if not answer:
            print("请先输入选项号，再按 Enter。")
            continue
        if answer.isdecimal() and minimum <= (number := int(answer)) <= len(candidates):
            return number
        print("选项号无效，请按菜单中的选项号输入。")
