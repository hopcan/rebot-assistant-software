from __future__ import annotations

from pathlib import Path

from fluentpy.qt import QtCore, Signal

from ctrl.static_identifier import run_static_identification


class StaticIdentifyThread(QtCore.QThread):
    """后台静力学参数辨识与验证图表渲染线程，避免阻塞 UI 主线程。"""

    log_message = Signal(str)
    finished_result = Signal(bool, dict)
    error_occurred = Signal(str)

    def __init__(
        self,
        arm_type: str,
        csv_path: str | Path,
        urdf_path: str | Path,
        out_dir: str | Path,
        *,
        method: str = "robust_wls",
        parent=None,
    ):
        super().__init__(parent)
        self.arm_type = arm_type
        self.csv_path = Path(csv_path)
        self.urdf_path = Path(urdf_path)
        self.out_dir = Path(out_dir)
        self.method = method

    def run(self) -> None:
        try:
            result = run_static_identification(
                arm_type=self.arm_type,
                csv_path=self.csv_path,
                urdf_path=self.urdf_path,
                out_dir=self.out_dir,
                method=self.method,
                on_log=self.log_message.emit,
            )
            self.finished_result.emit(True, result)
        except Exception as e:
            msg = f"Static identification failed: {e}"
            self.log_message.emit(f"[ERROR] {msg}")
            self.error_occurred.emit(msg)
            self.finished_result.emit(False, {"error": str(e)})
