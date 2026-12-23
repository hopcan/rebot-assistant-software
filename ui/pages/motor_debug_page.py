from __future__ import annotations

from core.app_state import AppState
from ui.pages.base_page import BasePage


class MotorDebugPage(BasePage):
    """单电机调试页面（待扩展）。"""

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_motor_debug", "motor_debug_page_detail", parent=parent)
        self.body.addStretch()
