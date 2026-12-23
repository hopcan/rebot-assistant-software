from __future__ import annotations

import yaml
from fluentpy import AccentButton, Button, DoubleSpinBox, HeaderCardWidget, MessageBox, Slider
from fluentpy.qt import QtCore, QtWidgets, Signal

from core.app_state import AppState
from core.config import get_arm_spec, resource_path
from ui.pages.base_page import BasePage, make_caption


class ArmControlPage(BasePage):
    """机械臂关节控制页面：左侧 3/4 为共用 OpenGL 仿真窗口，右侧为 7 关节滑杆与输入框控制面板。"""

    # 更新仿真窗口关节位置
    sim_joints_changed = Signal(list)
    # 重置仿真机械臂（归零并清空轨迹）
    sim_reset_requested = Signal()
    # 实机移动请求（仅在已连接且用户弹窗确认后触发）
    real_joints_move_requested = Signal(list)
    # 实机 Home 归零请求（已连接时点击 Home 归零触发）
    real_home_requested = Signal()

    _SLIDER_SCALE = 100  # 滑杆整数步进 1 对应 0.01 rad
    _GRIPPER_INDEX = 6   # J7 夹爪索引
    _GRIPPER_SIM_SCALE = -0.0097  # 夹爪电机角度(rad) -> 仿真平移量(m)换算系数

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_control", "arm_control_page_detail", parent=parent)

        self._syncing = False
        self._confirming = False
        self._joint_names: list[str] = []
        self._joint_limits: list[tuple[float, float]] = []
        self._committed_positions: list[float] = []
        self._sliders: list[Slider] = []
        self._spinboxes: list[DoubleSpinBox] = []
        self._joint_labels: list[QtWidgets.QLabel] = []
        self._actual_labels: list[QtWidgets.QLabel] = []

        # 左侧 3/4 仿真视图 + 右侧 1/4 关节控制卡片
        self.sim_view_card, self.sim_slot_layout = self.create_sim_view_card()
        self.joint_ctrl_card = HeaderCardWidget(self.t("joint_ctrl_card"))
        self.joint_ctrl_card.setMinimumWidth(260)
        self.register_i18n(self.joint_ctrl_card, "joint_ctrl_card")

        # 当前实机关节角度只读显示区 (rad)
        self.actual_title_label = make_caption(self.t("joint_actual_label"), muted=True)
        self.register_i18n(self.actual_title_label, "joint_actual_label")
        self.joint_ctrl_card.body_layout.addWidget(self.actual_title_label)

        actual_grid = QtWidgets.QGridLayout()
        actual_grid.setHorizontalSpacing(12)
        actual_grid.setVerticalSpacing(4)
        for idx in range(7):
            lbl = QtWidgets.QLabel(f"J{idx + 1}: --")
            lbl.setStyleSheet("font-family: Consolas, monospace; font-size: 12px;")
            actual_grid.addWidget(lbl, idx // 2, idx % 2)
            self._actual_labels.append(lbl)
        self.joint_ctrl_card.body_layout.addLayout(actual_grid)

        # 目标关节角度输入区（滑杆与输入框仅作控制输入，不被实机反馈覆盖）
        self.target_title_label = make_caption(self.t("joint_target_label"), muted=True)
        self.register_i18n(self.target_title_label, "joint_target_label")
        self.joint_ctrl_card.body_layout.addWidget(self.target_title_label)

        self._joints_layout = QtWidgets.QVBoxLayout()
        self._joints_layout.setSpacing(10)
        self.joint_ctrl_card.body_layout.addLayout(self._joints_layout)

        self._build_joint_rows(7)

        self.joint_ctrl_card.body_layout.addStretch(1)

        btn_layout = QtWidgets.QVBoxLayout()
        btn_layout.setSpacing(8)

        self.confirm_btn = AccentButton(self.t("joint_confirm_btn"))
        self.confirm_btn.clicked.connect(self._on_confirm_clicked)
        self.register_i18n(self.confirm_btn, "joint_confirm_btn")
        btn_layout.addWidget(self.confirm_btn)

        self.reset_zero_btn = Button(self.t("joint_reset_zero"))
        self.reset_zero_btn.clicked.connect(self._on_reset_zero_clicked)
        self.register_i18n(self.reset_zero_btn, "joint_reset_zero")
        btn_layout.addWidget(self.reset_zero_btn)

        self.joint_ctrl_card.body_layout.addLayout(btn_layout)

        self.sim_row = QtWidgets.QHBoxLayout()
        self.sim_row.setSpacing(16)
        self.sim_row.addWidget(self.sim_view_card, 3)
        self.sim_row.addWidget(self.joint_ctrl_card, 1)
        self.body.addLayout(self.sim_row, 1)

        self.load_arm_config(self.appstate.get("sim_arm_type"))
        self.update_connection_state(bool(self.appstate.get("arm_connected")))

    def update_connection_state(self, connected: bool) -> None:
        """断开连接时清空实机角度显示；Home 归零按钮在连接与未连接状态下均可用。"""
        self.reset_zero_btn.setEnabled(True)
        if not connected:
            self.update_actual_joints(None)

    def update_actual_joints(self, positions: list[float] | None) -> None:
        """更新当前实际机械臂关节角度显示（rad），不干扰滑杆与输入框的目标值输入。"""
        if positions is None:
            for idx, lbl in enumerate(self._actual_labels):
                lbl.setText(f"J{idx + 1}: --")
            return
        for idx, lbl in enumerate(self._actual_labels):
            if idx < len(positions):
                lbl.setText(f"J{idx + 1}: {float(positions[idx]):+.3f}")
            else:
                lbl.setText(f"J{idx + 1}: --")

    def _build_joint_rows(self, count: int) -> None:
        for idx in range(count):
            row = QtWidgets.QHBoxLayout()
            row.setSpacing(8)

            lbl = QtWidgets.QLabel(f"J{idx + 1}")
            lbl.setFixedWidth(26)

            slider = Slider(QtCore.Qt.Orientation.Horizontal)
            slider.setRange(-314, 314)
            slider.setValue(0)

            spin = DoubleSpinBox()
            spin.setDecimals(2)
            spin.setSingleStep(0.05)
            spin.setRange(-3.14, 3.14)
            spin.setValue(0.0)
            spin.setFixedWidth(96)

            slider.valueChanged.connect(lambda val, i=idx: self._on_slider_changed(i, val))
            spin.valueChanged.connect(lambda val, i=idx: self._on_spin_changed(i, val))

            row.addWidget(lbl)
            row.addWidget(slider, 1)
            row.addWidget(spin)
            self._joints_layout.addLayout(row)

            self._joint_labels.append(lbl)
            self._sliders.append(slider)
            self._spinboxes.append(spin)

    def load_arm_config(self, arm_type: str) -> None:
        """按 DM / RS 配置文件刷新各关节名称与限位范围，并归零。"""
        spec = get_arm_spec(arm_type)
        cfg_path = resource_path(spec.config_yaml)
        with open(cfg_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        joints = cfg.get("joints", [])
        self._joint_names = []
        self._joint_limits = []
        init_positions: list[float] = []

        self._syncing = True
        try:
            for idx in range(len(self._sliders)):
                if idx < len(joints):
                    j = joints[idx]
                    name = str(j.get("name", f"J{idx + 1}")).strip()
                    pmin = float(j.get("posmin", -3.14))
                    pmax = float(j.get("posmax", 3.14))
                else:
                    name, pmin, pmax = f"J{idx + 1}", -3.14, 3.14

                self._joint_names.append(name)
                self._joint_limits.append((pmin, pmax))
                self._joint_labels[idx].setToolTip(f"J{idx + 1}: {name} [{pmin:.2f}, {pmax:.2f}] rad")

                default_val = min(max(0.0, pmin), pmax)
                init_positions.append(default_val)

                self._sliders[idx].setRange(
                    int(round(pmin * self._SLIDER_SCALE)),
                    int(round(pmax * self._SLIDER_SCALE)),
                )
                self._sliders[idx].setValue(int(round(default_val * self._SLIDER_SCALE)))

                self._spinboxes[idx].setRange(pmin, pmax)
                self._spinboxes[idx].setValue(default_val)
        finally:
            self._syncing = False

        self._committed_positions = list(init_positions)
        self.sim_joints_changed.emit(self._to_sim_positions(init_positions))

    def _to_sim_positions(self, positions: list[float]) -> list[float]:
        """转换为仿真窗口关节值（J7 夹爪乘以 -0.0097，滑块与实机值不变）。"""
        sim_pos = list(positions)
        if len(sim_pos) > self._GRIPPER_INDEX:
            sim_pos[self._GRIPPER_INDEX] = sim_pos[self._GRIPPER_INDEX] * self._GRIPPER_SIM_SCALE
        return sim_pos

    def current_positions(self) -> list[float]:
        return [round(sb.value(), 4) for sb in self._spinboxes]

    def set_positions(self, positions: list[float], *, commit: bool = True) -> None:
        """同步更新滑杆与输入框显示（不触发指令下发）。"""
        self._syncing = True
        try:
            for idx, val in enumerate(positions[: len(self._sliders)]):
                pmin, pmax = self._joint_limits[idx]
                clamped = min(max(float(val), pmin), pmax)
                self._sliders[idx].setValue(int(round(clamped * self._SLIDER_SCALE)))
                self._spinboxes[idx].setValue(clamped)
        finally:
            self._syncing = False
        if commit:
            self._committed_positions = self.current_positions()

    def _on_slider_changed(self, idx: int, slider_val: int) -> None:
        if self._syncing:
            return
        rad = slider_val / self._SLIDER_SCALE
        self._syncing = True
        try:
            self._spinboxes[idx].setValue(rad)
        finally:
            self._syncing = False

    def _on_spin_changed(self, idx: int, rad: float) -> None:
        if self._syncing:
            return
        self._syncing = True
        try:
            self._sliders[idx].setValue(int(round(rad * self._SLIDER_SCALE)))
        finally:
            self._syncing = False

    def _on_confirm_clicked(self) -> None:
        """点击“确定”按钮后才发送指令：未连接仅动仿真，已连接弹窗确认后仿真与实机同步动。"""
        target = self.current_positions()
        if not self.appstate.get("arm_connected"):
            self._committed_positions = list(target)
            self.sim_joints_changed.emit(self._to_sim_positions(target))
            return
        self._request_connected_move(target)

    def _on_reset_zero_clicked(self) -> None:
        """Home 归零：始终将滑杆与输入框归零；未连接时归零仿真，已连接时下发实机平滑回零。"""
        zeros = [min(max(0.0, pmin), pmax) for pmin, pmax in self._joint_limits]
        self.set_positions(zeros, commit=True)
        if self.appstate.get("arm_connected"):
            self.real_home_requested.emit()
            return
        self.sim_joints_changed.emit(self._to_sim_positions(zeros))
        self.sim_reset_requested.emit()

    def _request_connected_move(self, target_positions: list[float]) -> None:
        """机械臂已连接时弹出确认框：确认后仿真与实机同步移动，取消则回弹到原位。"""
        if self._confirming:
            return

        self._confirming = True
        try:
            joints_text = ", ".join(f"J{i + 1}={v:.2f}" for i, v in enumerate(target_positions))
            box = MessageBox(
                self.t("joint_confirm_title"),
                self.t("joint_confirm_content").format(joints=joints_text),
                parent=self.window(),
            )
            box.yes_button.setText(self.t("joint_confirm_yes"))
            box.cancel_button.setText(self.t("joint_confirm_cancel"))
            accepted = box.exec() == QtWidgets.QDialog.DialogCode.Accepted
        finally:
            self._confirming = False

        if accepted:
            self._committed_positions = list(target_positions)
            # 已连接实机时，不再直接驱动仿真窗口；仅下发实机指令，由实机反馈驱动仿真
            self.real_joints_move_requested.emit(list(target_positions))
        else:
            # 取消移动：滑杆与输入框恢复至上次确认的位置
            self.set_positions(self._committed_positions, commit=False)
