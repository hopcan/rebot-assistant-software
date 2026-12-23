import ctypes
import sys

from fluentpy.qt import QtGui, QtWidgets

from core.config import resource_path
from ui.main_window import HomeWindow


def main() -> int:
    # 让 Windows 任务栏将该进程识别为独立应用，从而显示自定义图标而非默认 Python 图标
    if sys.platform == "win32":
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(
            "seeed.rebot.assistant"
        )

    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("reBot Assistant")
    app.setApplicationDisplayName("reBot Assistant")
    app_icon = QtGui.QIcon(str(resource_path("ico/robotic_arm.ico")))
    app.setWindowIcon(app_icon)

    window = HomeWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
