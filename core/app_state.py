from fluentpy.qt import QtCore, Signal


class AppState(QtCore.QObject):
    changed = Signal(str, object)        # (字段名, 新值)

    _DEFAULTS = {
        "arm_connected": False,
        "motor_connected": False,
        "collision_visible": False,
        "traj_visible": False,
        "change_mode_enabled": True,
        "collect_static_data": False,
        "language": "zh",
        "selected_device": None,
        "selected_device_type": None,
        "sim_arm_type": "dm",
        "channel": None,
    }

    def __init__(self):
        super().__init__()
        self._values = dict(self._DEFAULTS)

    def get(self, name):
        return self._values[name]

    def set(self, name, value):
        if self._values[name] == value:   # 值没变就不通知
            return
        self._values[name] = value
        self.changed.emit(name, value)   # 主线程刷新 UI 界面

    def toggle(self, name):
        self.set(name, not self._values[name])
