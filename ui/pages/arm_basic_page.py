from __future__ import annotations

import time

from fluentpy import HeaderCardWidget, LoadingButton, TextEdit
from fluentpy.qt import QtWidgets, Signal

from core.app_state import AppState
from ui.pages.base_page import BasePage


class ArmBasicPage(BasePage):
    """机械臂基本功能页面：包含设置零点（带加载动画按钮）与日志输出区。"""

    set_zero_requested = Signal()

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_basic", "arm_basic_page_detail", parent=parent)

        # 基本操作卡片
        self.basic_card = HeaderCardWidget(self.t("arm_basic_card"))
        self.register_i18n(self.basic_card, "arm_basic_card")

        btn_row = QtWidgets.QHBoxLayout()
        btn_row.setSpacing(16)
        self.set_zero_btn = LoadingButton(self.t("arm_set_zero_btn"))
        self.set_zero_btn.setMinimumSize(140, 38)
        self.set_zero_btn.clicked.connect(self._on_set_zero_clicked)
        self.register_i18n(self.set_zero_btn, "arm_set_zero_btn")
        btn_row.addWidget(self.set_zero_btn)
        btn_row.addStretch(1)
        self.basic_card.body_layout.addLayout(btn_row)
        self.body.addWidget(self.basic_card)

        # 日志区（只读 + FluentScrollBar + 智能滚底）
        self.basic_log_area = self.create_log_area("arm_basic_log_area", min_height=220)
        self.body.addWidget(self.basic_log_area, 1)

    def set_zero_loading(self, loading: bool) -> None:
        self.set_zero_btn.set_loading(bool(loading))

    def append_log(self, message: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.append_log_line(self.basic_log_area, f"[{ts}] {message}")

    def clear_log(self) -> None:
        self.basic_log_area.clear()

    def _on_set_zero_clicked(self) -> None:
        if self.set_zero_btn.is_loading():
            return
        self.set_zero_requested.emit()
