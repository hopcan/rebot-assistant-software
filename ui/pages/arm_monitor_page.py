from __future__ import annotations

import yaml
from fluentpy import HeaderCardWidget
from fluentpy.qt import QtCore, QtWidgets

from core.app_state import AppState
from core.config import get_arm_spec, resource_path
from ui.pages.base_page import BasePage, make_caption


class ArmMonitorPage(BasePage):
    """机械臂各关节电机实时观测页面：每个电机独立一张卡片，展示角度、速度、力矩与温度。"""

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_monitor", "arm_monitor_page_detail", parent=parent)
        self._connected = False
        self._arm_type: str = "dm"
        self._joint_names: list[str] = [f"Joint {i + 1}" for i in range(7)]
        self._motor_cards: list[HeaderCardWidget] = []
        self._metric_name_labels: list[tuple[QtWidgets.QLabel, str]] = []
        self._value_labels: list[dict[str, QtWidgets.QLabel]] = []
        self._value_font = self.font()
        self._value_font.setFamily("Consolas")
        self._value_font.setPointSize(11)
        self._value_font.setBold(True)

        self.status_label = make_caption(self.t("arm_monitor_disconnected"), muted=True)
        self.body.addWidget(self.status_label)

        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(16)
        grid.setVerticalSpacing(16)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        for idx in range(7):
            card = self._build_motor_card(idx)
            grid.addWidget(card, idx // 2, idx % 2)
            self._motor_cards.append(card)

        self.body.addLayout(grid)
        self.body.addStretch(1)

        self.load_arm_config(self.appstate.get("sim_arm_type"))
        self.update_connection_state(bool(self.appstate.get("arm_connected")))

    def _build_motor_card(self, idx: int) -> HeaderCardWidget:
        card = HeaderCardWidget(f"J{idx + 1} · {self._joint_names[idx]} (ID {idx + 1})")
        card.header_widget.setFixedHeight(44)

        metrics_grid = QtWidgets.QGridLayout()
        metrics_grid.setHorizontalSpacing(16)
        metrics_grid.setVerticalSpacing(10)
        metrics_grid.setColumnStretch(0, 1)
        metrics_grid.setColumnStretch(1, 1)

        value_map: dict[str, QtWidgets.QLabel] = {}
        metric_defs = [
            ("pos", "arm_monitor_angle", 0, 0),
            ("vel", "arm_monitor_vel", 0, 1),
            ("torq", "arm_monitor_torq", 1, 0),
            ("temp", "arm_monitor_temp", 1, 1),
        ]

        for field_key, i18n_key, r, c in metric_defs:
            cell = QtWidgets.QVBoxLayout()
            cell.setSpacing(2)

            name_lbl = make_caption(self.t(i18n_key), muted=True)
            val_lbl = QtWidgets.QLabel("--")
            val_lbl.setFont(self._value_font)
            val_lbl.setWordWrap(True)
            val_lbl.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)

            cell.addWidget(name_lbl)
            cell.addWidget(val_lbl)
            metrics_grid.addLayout(cell, r, c)

            self._metric_name_labels.append((name_lbl, i18n_key))
            value_map[field_key] = val_lbl

        card.body_layout.addLayout(metrics_grid)
        self._value_labels.append(value_map)
        return card

    def load_arm_config(self, arm_type: str) -> None:
        """按 DM / RS 配置文件更新 7 张电机卡片标题中的关节名称。"""
        spec = get_arm_spec(arm_type)
        self._arm_type = spec.key
        cfg_path = resource_path(spec.config_yaml)
        with open(cfg_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        joints = cfg.get("joints", [])
        self._joint_names = []
        for idx, card in enumerate(self._motor_cards):
            if idx < len(joints):
                name = str(joints[idx].get("name", f"Joint {idx + 1}")).strip()
            else:
                name = f"Joint {idx + 1}"
            self._joint_names.append(name)
            card.set_title(f"J{idx + 1} · {name} (ID {idx + 1})")

    def update_connection_state(self, connected: bool) -> None:
        self._connected = bool(connected)
        self.status_label.setText(
            self.t("arm_monitor_connected") if self._connected else self.t("arm_monitor_disconnected")
        )
        if not self._connected:
            self.clear_telemetry()

    def clear_telemetry(self) -> None:
        for vmap in self._value_labels:
            for lbl in vmap.values():
                lbl.setText("--")

    def update_telemetry(self, motors_data: list[dict]) -> None:
        """用控制线程推送的 7 关节电机实时数据刷新每张卡片。"""
        temp_fmt = self.t("arm_monitor_temp_fmt")
        for idx, vmap in enumerate(self._value_labels):
            if idx >= len(motors_data):
                continue
            item = motors_data[idx]
            pos = item.get("pos")
            vel = item.get("vel")
            torq = item.get("torq")
            t_mos = item.get("t_mos")
            t_rotor = item.get("t_rotor")

            vmap["pos"].setText("--" if pos is None else f"{pos:+.3f} rad")
            vmap["vel"].setText("--" if vel is None else f"{vel:+.3f} rad/s")
            vmap["torq"].setText("--" if torq is None else f"{torq:+.3f} N·m")

            if t_mos is None and t_rotor is None:
                vmap["temp"].setText("--")
            else:
                mos_val = float(t_mos) if t_mos is not None else 0.0
                rotor_val = float(t_rotor) if t_rotor is not None else 0.0
                if self._arm_type == "rs":
                    temp_val = mos_val if (t_mos is not None and abs(mos_val) >= 1e-6) else rotor_val
                    vmap["temp"].setText(f"{temp_val:.1f}°C")
                else:
                    vmap["temp"].setText(temp_fmt.format(mos=mos_val, rotor=rotor_val))

    def retranslate(self) -> None:
        super().retranslate()
        self.status_label.setText(
            self.t("arm_monitor_connected") if self._connected else self.t("arm_monitor_disconnected")
        )
        for lbl, key in self._metric_name_labels:
            lbl.setText(self.t(key))
