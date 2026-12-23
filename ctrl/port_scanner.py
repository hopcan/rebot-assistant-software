from __future__ import annotations

import can
import serial.tools.list_ports


def _emit_log(log_handle, message: str) -> None:
    if log_handle is None:
        return
    if callable(log_handle):
        log_handle(message)
    elif hasattr(log_handle, "append"):
        log_handle.append(message)


def get_ports(log_handle=None):
    """扫描当前可用的串口与 PCAN 通道，不依赖 Qt 控件。"""
    serial_ports = []
    pcan_ports = []
    try:
        serial_ports = serial.tools.list_ports.comports()
    except Exception as e:
        _emit_log(log_handle, f"串口扫描失败，跳过: {e}")
    try:
        pcan_ports = can.detect_available_configs(interfaces="pcan")
    except Exception as e:
        _emit_log(log_handle, f"PCAN 扫描失败，跳过: {e}")
        pcan_ports = []

    return serial_ports, pcan_ports
