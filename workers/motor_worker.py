from __future__ import annotations

import re
import time

from fluentpy.qt import QtCore, Signal
from motorbridge import Controller

from core.config import get_arm_spec
from ctrl.motor_handle import motor_handle

_PCAN_RE = re.compile(r"^PCAN_USBBUS(\d+)$", re.IGNORECASE)


def _normalize_channel(channel: str) -> str:
    ch = channel.strip()
    m = _PCAN_RE.match(ch)
    if m:
        return f"can{int(m.group(1)) - 1}"
    return ch


class MotorControlThread(QtCore.QThread):
    """单电机调试/扫描线程（PySide6）。"""

    mode_result = Signal(dict)
    connected = Signal(str)
    mode_config_signal = Signal(dict)
    error_occurred = Signal(str)
    log_message = Signal(str)

    def __init__(self, channel: str, motor_type: str = "dm", parent=None):
        super().__init__(parent)
        self.channel = _normalize_channel(channel)
        self.baudrate = 921600
        self.spec = get_arm_spec(motor_type)
        self.motor_ver = self.spec.motor_ver
        self.motor_handle_ver = self.spec.motor_ver

        self._is_running = True
        self.handle = None
        self.ctrl = None
        self.addt = 0.0
        self.mode = None
        self.mode_is_running = True
        self.start_id = 0x01
        self.end_id = 0x10

        self.mode_config_signal.connect(self._on_mode_config)

    def set_mode_config(self, config: dict) -> None:
        """供 UI 主线程调用的模式及参数下发入口。"""
        self.mode_config_signal.emit(config)

    def run(self):
        try:
            if "can" in self.channel.lower():
                self.ctrl = Controller(self.channel)
            elif any(k in self.channel.lower() for k in ("com", "tty", "cu.")):
                self.ctrl = Controller.from_dm_serial(self.channel, self.baudrate)
            else:
                self.error_occurred.emit(f"Unsupported channel: {self.channel}")
                self.connected.emit("连接失败")
                return

            with motor_handle(
                self.ctrl, motor_version=self.motor_ver, log_handle=self.log_message
            ) as handle:
                self.handle = handle
                self.connected.emit("连接成功")
                self._is_running = True
                while self._is_running:
                    if self.mode == "scan_motor":
                        found_motors = self.handle.scan_motor(
                            start_can_id=self.start_id, end_can_id=self.end_id
                        )
                        self.mode = "wait_motor"
                        self.mode_result.emit({"scan_mode": found_motors})
                    time.sleep(0.01)
                self.connected.emit("断开连接")
                self._is_running = False
        except Exception as e:
            self.error_occurred.emit(str(e))
            self.connected.emit("连接失败")
            return
        finally:
            self.handle = None
            if self.ctrl is not None:
                for fn_name in ("close_bus", "close"):
                    fn = getattr(self.ctrl, fn_name, None)
                    if callable(fn):
                        try:
                            fn()
                        except Exception:
                            pass
                self.ctrl = None

    def _on_mode_config(self, config: dict) -> None:
        if not config:
            return
        mode_name = next(iter(config.keys()))
        params = config[mode_name] or {}
        if "start id" in params:
            self.start_id = params["start id"]
        if "end id" in params:
            self.end_id = params["end id"]
        self.mode = mode_name

    def stop(self) -> None:
        self._is_running = False
        self.wait()
