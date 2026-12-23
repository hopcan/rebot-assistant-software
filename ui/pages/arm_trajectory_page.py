from __future__ import annotations

import time

import yaml
from fluentpy import AccentButton, Button, CheckBox, DoubleSpinBox, HeaderCardWidget, Slider, ToggleButton
from fluentpy.qt import QtCore, QtWidgets, Signal

from core.app_state import AppState
from core.config import get_arm_spec, resource_path
from ui.pages.base_page import BasePage


class ArmTrajectoryPage(BasePage):
    """机械臂轨迹规划页面：左侧 3/4 共用仿真窗口，右侧为轨迹类型、目标位姿、夹爪、时长与控制按钮。"""

    # (mode: "linear" | "geodesic" | "home", target_pose, duration_s, gripper_target_rad)
    trajectory_requested = Signal(str, list, float, float)

    _GRIPPER_SLIDER_SCALE = 100  # 滑杆步进 1 对应 0.01 rad

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_trajectory", "arm_trajectory_page_detail", parent=parent)

        self._selected_mode = "linear"
        self._syncing_gripper = False
        self._gripper_limits: tuple[float, float] = (-5.2, 0.0)

        # 左侧 3/4 仿真视图 + 右侧 1/4 轨迹控制面板
        self.sim_view_card, self.sim_slot_layout = self.create_sim_view_card()
        self.traj_ctrl_card = HeaderCardWidget(self.t("traj_ctrl_card"))
        self.traj_ctrl_card.header_widget.setFixedHeight(52)
        self.traj_ctrl_card.setMinimumWidth(260)
        self.register_i18n(self.traj_ctrl_card, "traj_ctrl_card")

        ctrl_layout = self.traj_ctrl_card.body_layout
        ctrl_layout.setSpacing(12)

        # 1. 轨迹类型互斥按钮（直线轨迹 / 测地线轨迹）
        self.type_label = QtWidgets.QLabel(self.t("traj_type_label"))
        self.type_label.setObjectName("muted")
        self.register_i18n(self.type_label, "traj_type_label")
        ctrl_layout.addWidget(self.type_label)

        mode_row = QtWidgets.QHBoxLayout()
        mode_row.setSpacing(8)
        self.mode_group = QtWidgets.QButtonGroup(self)
        self.mode_group.setExclusive(True)
        self.mode_buttons: dict[str, ToggleButton] = {}
        for mode_key, text_key in (
            ("linear", "traj_linear_btn"),
            ("geodesic", "traj_geodesic_btn"),
        ):
            btn = ToggleButton(self.t(text_key))
            btn.setMinimumHeight(34)
            self.mode_group.addButton(btn)
            self.mode_buttons[mode_key] = btn
            self.register_i18n(btn, text_key)
            mode_row.addWidget(btn, 1)
        self.mode_buttons["linear"].setChecked(True)
        self.mode_group.buttonToggled.connect(self._on_mode_toggled)
        ctrl_layout.addLayout(mode_row)

        # 2. 目标位姿输入：x, y, z, r, p, y + 仅约束位置 (XYZ) 开关
        self.pose_label = QtWidgets.QLabel(self.t("traj_pose_label"))
        self.pose_label.setObjectName("muted")
        self.register_i18n(self.pose_label, "traj_pose_label")
        ctrl_layout.addWidget(self.pose_label)

        self.pos_only_check = CheckBox(self.t("traj_pos_only"))
        self.pos_only_check.setChecked(False)
        self.pos_only_check.toggled.connect(self._on_pos_only_toggled)
        self.register_i18n(self.pos_only_check, "traj_pos_only")
        ctrl_layout.addWidget(self.pos_only_check)

        pose_grid = QtWidgets.QGridLayout()
        pose_grid.setHorizontalSpacing(8)
        pose_grid.setVerticalSpacing(8)

        self.pose_spins: dict[str, DoubleSpinBox] = {}
        pose_fields = (
            ("x", "X", -1.2, 1.2, 0.25, 3, 0.02),
            ("y", "Y", -1.2, 1.2, 0.00, 3, 0.02),
            ("z", "Z", 0.0, 1.2, 0.25, 3, 0.02),
            ("roll", "Roll", -3.14, 3.14, 0.00, 2, 0.05),
            ("pitch", "Pitch", -3.14, 3.14, 0.00, 2, 0.05),
            ("yaw", "Yaw", -3.14, 3.14, 0.00, 2, 0.05),
        )
        for row_idx, (key, label_text, lo, hi, default, decimals, step) in enumerate(pose_fields):
            lbl = QtWidgets.QLabel(label_text)
            lbl.setFixedWidth(40)
            spin = DoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setDecimals(decimals)
            spin.setSingleStep(step)
            spin.setValue(default)
            pose_grid.addWidget(lbl, row_idx, 0)
            pose_grid.addWidget(spin, row_idx, 1)
            self.pose_spins[key] = spin
        ctrl_layout.addLayout(pose_grid)

        # 3. 夹爪关节 J7 目标控制（MIT 五次多项式平滑插值）
        self.gripper_label = QtWidgets.QLabel(self.t("traj_gripper_label"))
        self.gripper_label.setObjectName("muted")
        self.register_i18n(self.gripper_label, "traj_gripper_label")
        ctrl_layout.addWidget(self.gripper_label)

        gripper_row = QtWidgets.QHBoxLayout()
        gripper_row.setSpacing(8)
        self.gripper_slider = Slider(QtCore.Qt.Orientation.Horizontal)
        self.gripper_slider.setRange(-520, 0)
        self.gripper_slider.setValue(0)
        self.gripper_spin = DoubleSpinBox()
        self.gripper_spin.setRange(-5.2, 0.0)
        self.gripper_spin.setDecimals(2)
        self.gripper_spin.setSingleStep(0.10)
        self.gripper_spin.setValue(0.0)
        self.gripper_spin.setFixedWidth(92)
        self.gripper_slider.valueChanged.connect(self._on_gripper_slider_changed)
        self.gripper_spin.valueChanged.connect(self._on_gripper_spin_changed)
        gripper_row.addWidget(self.gripper_slider, 1)
        gripper_row.addWidget(self.gripper_spin)
        ctrl_layout.addLayout(gripper_row)

        # 4. 运动时间单独输入
        time_row = QtWidgets.QHBoxLayout()
        time_row.setSpacing(8)
        self.time_label = QtWidgets.QLabel(self.t("traj_time_label"))
        self.register_i18n(self.time_label, "traj_time_label")
        self.duration_spin = DoubleSpinBox()
        self.duration_spin.setRange(0.2, 30.0)
        self.duration_spin.setDecimals(1)
        self.duration_spin.setSingleStep(0.5)
        self.duration_spin.setValue(3.0)
        time_row.addWidget(self.time_label)
        time_row.addWidget(self.duration_spin, 1)
        ctrl_layout.addLayout(time_row)

        # 4. 状态显示
        self.status_label = QtWidgets.QLabel(self.t("traj_status_ready"))
        self.status_label.setObjectName("muted")
        self.status_label.setWordWrap(True)
        self._status_key = "traj_status_ready"
        ctrl_layout.addWidget(self.status_label)

        ctrl_layout.addStretch(1)

        # 5. 确认执行 & Home 归零按钮
        btn_layout = QtWidgets.QVBoxLayout()
        btn_layout.setSpacing(8)

        self.confirm_btn = AccentButton(self.t("traj_confirm_btn"))
        self.confirm_btn.clicked.connect(self._on_confirm_clicked)
        self.register_i18n(self.confirm_btn, "traj_confirm_btn")
        btn_layout.addWidget(self.confirm_btn)

        self.home_btn = Button(self.t("traj_home_btn"))
        self.home_btn.clicked.connect(self._on_home_clicked)
        self.register_i18n(self.home_btn, "traj_home_btn")
        btn_layout.addWidget(self.home_btn)

        ctrl_layout.addLayout(btn_layout)

        self.sim_row = QtWidgets.QHBoxLayout()
        self.sim_row.setSpacing(16)
        self.sim_row.addWidget(self.sim_view_card, 3)
        self.sim_row.addWidget(self.traj_ctrl_card, 1)
        self.body.addLayout(self.sim_row, 1)

        # 底部日志区：输出规划信息与报错（只读 + FluentScrollBar + 智能滚底）
        self.traj_log_area = self.create_log_area("traj_log_area", min_height=150)
        self.body.addWidget(self.traj_log_area)

        self.load_arm_config(self.appstate.get("sim_arm_type"))

    def load_arm_config(self, arm_type: str) -> None:
        """按 DM / RS 配置文件更新夹爪 J7 限位范围。"""
        spec = get_arm_spec(arm_type)
        cfg_path = resource_path(spec.config_yaml)
        pmin, pmax = -5.2, 0.0
        try:
            with open(cfg_path, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
            joints = cfg.get("joints", [])
            if len(joints) >= 7:
                pmin = float(joints[6].get("posmin", pmin))
                pmax = float(joints[6].get("posmax", pmax))
        except Exception:
            pass
        self._gripper_limits = (pmin, pmax)
        default_val = min(max(0.0, pmin), pmax)
        self._syncing_gripper = True
        try:
            self.gripper_slider.setRange(
                int(round(pmin * self._GRIPPER_SLIDER_SCALE)),
                int(round(pmax * self._GRIPPER_SLIDER_SCALE)),
            )
            self.gripper_slider.setValue(int(round(default_val * self._GRIPPER_SLIDER_SCALE)))
            self.gripper_spin.setRange(pmin, pmax)
            self.gripper_spin.setValue(default_val)
        finally:
            self._syncing_gripper = False

    def gripper_position(self) -> float:
        return round(float(self.gripper_spin.value()), 4)

    def _on_gripper_slider_changed(self, slider_val: int) -> None:
        if self._syncing_gripper:
            return
        self._syncing_gripper = True
        try:
            self.gripper_spin.setValue(slider_val / self._GRIPPER_SLIDER_SCALE)
        finally:
            self._syncing_gripper = False

    def _on_gripper_spin_changed(self, rad: float) -> None:
        if self._syncing_gripper:
            return
        self._syncing_gripper = True
        try:
            self.gripper_slider.setValue(int(round(rad * self._GRIPPER_SLIDER_SCALE)))
        finally:
            self._syncing_gripper = False

    def append_log(self, message: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.append_log_line(self.traj_log_area, f"[{ts}] {message}")

    def clear_log(self) -> None:
        self.traj_log_area.clear()

    @property
    def selected_mode(self) -> str:
        return self._selected_mode

    def target_pose(self) -> list[float]:
        xyz = [
            self.pose_spins["x"].value(),
            self.pose_spins["y"].value(),
            self.pose_spins["z"].value(),
        ]
        if self.pos_only_check.isChecked():
            return xyz
        return [
            *xyz,
            self.pose_spins["roll"].value(),
            self.pose_spins["pitch"].value(),
            self.pose_spins["yaw"].value(),
        ]

    def _on_pos_only_toggled(self, pos_only: bool) -> None:
        for key in ("roll", "pitch", "yaw"):
            self.pose_spins[key].setEnabled(not pos_only)

    def duration(self) -> float:
        return float(self.duration_spin.value())

    def set_status_key(self, key: str, extra: str = "") -> None:
        self._status_key = key
        text = self.t(key)
        self.status_label.setText(f"{text} {extra}".strip() if extra else text)

    def set_controls_enabled(self, enabled: bool) -> None:
        self.confirm_btn.setEnabled(enabled)
        self.home_btn.setEnabled(enabled)

    def retranslate(self) -> None:
        super().retranslate()
        self.status_label.setText(self.t(self._status_key))

    def _on_mode_toggled(self, btn, checked: bool) -> None:
        if not checked:
            return
        for key, button in self.mode_buttons.items():
            if button is btn:
                self._selected_mode = key
                break

    def _on_confirm_clicked(self) -> None:
        self.trajectory_requested.emit(
            self._selected_mode, self.target_pose(), self.duration(), self.gripper_position()
        )

    def _on_home_clicked(self) -> None:
        pmin, pmax = self._gripper_limits
        home_g = min(max(0.0, pmin), pmax)
        self._syncing_gripper = True
        try:
            self.gripper_spin.setValue(home_g)
            self.gripper_slider.setValue(int(round(home_g * self._GRIPPER_SLIDER_SCALE)))
        finally:
            self._syncing_gripper = False
        self.trajectory_requested.emit("home", [], self.duration(), home_g)
