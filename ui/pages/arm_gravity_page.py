from __future__ import annotations

from fluentpy import AccentButton, Button, HeaderCardWidget
from fluentpy.qt import QtWidgets, Signal

from core.app_state import AppState
from ui.pages.base_page import BasePage, make_caption


class ArmGravityPage(BasePage):
    """机械臂重力补偿页面：左侧 3/4 为共用 OpenGL 仿真窗口，右侧为参数源切换与重力补偿开关。"""

    # 请求开启(True)或关闭(False)重力补偿模式
    gravity_toggle_requested = Signal(bool)
    # 切换重力补偿参数来源："old" | "new"（仅在重力补偿开启前允许）
    gravity_source_changed = Signal(str)

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_gravity", "arm_gravity_page_detail", parent=parent)
        self._gravity_active = False
        self._returning_home = False
        self._has_new_result = False
        self._selected_source = "old"
        self._active_file_name = "-"

        # 左侧 3/4 仿真视图 + 右侧 1/4 重力补偿控制卡片
        self.sim_view_card, self.sim_slot_layout = self.create_sim_view_card()
        self.gravity_ctrl_card = HeaderCardWidget(self.t("gravity_ctrl_card"))
        self.gravity_ctrl_card.header_widget.setFixedHeight(52)
        self.gravity_ctrl_card.setMinimumWidth(250)
        self.register_i18n(self.gravity_ctrl_card, "gravity_ctrl_card")

        self.status_label = make_caption(self.t("gravity_status_off"), muted=True)
        self.gravity_ctrl_card.body_layout.addWidget(self.status_label)

        # 重力补偿参数来源切换（旧 / 新，开启前可切换，运行中锁定）
        self.param_label = make_caption(self.t("gravity_param_label"), muted=True)
        self.register_i18n(self.param_label, "gravity_param_label")
        self.gravity_ctrl_card.body_layout.addWidget(self.param_label)

        src_row = QtWidgets.QHBoxLayout()
        src_row.setSpacing(8)
        self.old_param_btn = Button(self.t("gravity_param_old"))
        self.old_param_btn.setCheckable(True)
        self.old_param_btn.setChecked(True)
        self.register_i18n(self.old_param_btn, "gravity_param_old")

        self.new_param_btn = Button(self.t("gravity_param_new"))
        self.new_param_btn.setCheckable(True)
        self.new_param_btn.setEnabled(False)
        self.register_i18n(self.new_param_btn, "gravity_param_new")

        self._src_group = QtWidgets.QButtonGroup(self)
        self._src_group.setExclusive(True)
        self._src_group.addButton(self.old_param_btn)
        self._src_group.addButton(self.new_param_btn)
        self.old_param_btn.clicked.connect(lambda: self._on_source_clicked("old"))
        self.new_param_btn.clicked.connect(lambda: self._on_source_clicked("new"))

        src_row.addWidget(self.old_param_btn, 1)
        src_row.addWidget(self.new_param_btn, 1)
        self.gravity_ctrl_card.body_layout.addLayout(src_row)

        self.param_file_label = make_caption(
            self.t("gravity_param_file").format(name=self._active_file_name), muted=True
        )
        self.gravity_ctrl_card.body_layout.addWidget(self.param_file_label)

        self.gravity_ctrl_card.body_layout.addStretch(1)

        self.gravity_toggle_btn = AccentButton(self.t("gravity_start_btn"))
        self.gravity_toggle_btn.clicked.connect(self._on_toggle_clicked)
        self.gravity_ctrl_card.body_layout.addWidget(self.gravity_toggle_btn)

        self.sim_row = QtWidgets.QHBoxLayout()
        self.sim_row.setSpacing(16)
        self.sim_row.addWidget(self.sim_view_card, 3)
        self.sim_row.addWidget(self.gravity_ctrl_card, 1)
        self.body.addLayout(self.sim_row, 1)

    @property
    def is_gravity_active(self) -> bool:
        return self._gravity_active

    @property
    def selected_source(self) -> str:
        return self._selected_source

    def set_new_result_available(self, available: bool) -> None:
        self._has_new_result = bool(available)
        if not self._has_new_result and self._selected_source == "new":
            self._selected_source = "old"
            self.old_param_btn.setChecked(True)
        self._refresh_source_buttons()

    def set_selected_source(self, source: str, *, file_name: str | None = None) -> None:
        self._selected_source = "new" if (source == "new" and self._has_new_result) else "old"
        self.old_param_btn.setChecked(self._selected_source == "old")
        self.new_param_btn.setChecked(self._selected_source == "new")
        if file_name is not None:
            self.set_active_param_file(file_name)

    def set_active_param_file(self, file_name: str) -> None:
        self._active_file_name = str(file_name or "-")
        self.param_file_label.setText(
            self.t("gravity_param_file").format(name=self._active_file_name)
        )

    def set_gravity_active(self, active: bool) -> None:
        """同步重力补偿运行状态到按钮与状态文案，运行中锁定参数切换。"""
        self._gravity_active = bool(active)
        self._returning_home = False
        self.gravity_toggle_btn.setEnabled(True)
        self._refresh_toggle_texts()
        self._refresh_source_buttons()

    def set_returning_home(self) -> None:
        """正在从重力补偿平滑回 Home：锁定所有操作按钮直至到达 Home。"""
        self._gravity_active = False
        self._returning_home = True
        self.gravity_toggle_btn.setEnabled(False)
        self._refresh_toggle_texts()
        self._refresh_source_buttons()

    def _refresh_source_buttons(self) -> None:
        can_switch = (not self._gravity_active) and (not self._returning_home)
        self.old_param_btn.setEnabled(can_switch)
        self.new_param_btn.setEnabled(can_switch and self._has_new_result)

    def _refresh_toggle_texts(self) -> None:
        if self._returning_home:
            self.gravity_toggle_btn.setText(self.t("gravity_returning_btn"))
            self.status_label.setText(self.t("gravity_status_returning"))
        elif self._gravity_active:
            self.gravity_toggle_btn.setText(self.t("gravity_stop_btn"))
            self.status_label.setText(self.t("gravity_status_on"))
        else:
            self.gravity_toggle_btn.setText(self.t("gravity_start_btn"))
            self.status_label.setText(self.t("gravity_status_off"))

    def _on_source_clicked(self, source: str) -> None:
        if self._gravity_active or self._returning_home:
            self.set_selected_source(self._selected_source)
            return
        if source == "new" and not self._has_new_result:
            self.set_selected_source("old")
            return
        self._selected_source = source
        self.gravity_source_changed.emit(source)

    def _on_toggle_clicked(self) -> None:
        self.gravity_toggle_requested.emit(not self._gravity_active)

    def retranslate(self) -> None:
        super().retranslate()
        self._refresh_toggle_texts()
        self.param_file_label.setText(
            self.t("gravity_param_file").format(name=self._active_file_name)
        )
