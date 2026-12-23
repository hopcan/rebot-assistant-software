from __future__ import annotations

from fluentpy import (
    Button,
    ComboBox,
    FluentIcon,
    HeaderCardWidget,
    TextEdit,
    ToggleButton,
    fluent_icon,
)
from fluentpy.qt import QtWidgets, Signal

from core.app_state import AppState
from ctrl.port_scanner import get_ports
from ui.pages.base_page import BasePage, make_label
from ui.widgets.fluent_picture import FluentPicture


class ConnectPage(BasePage):
    """连接设备页面：设备/型号选择、端口扫描、线程状态展示、日志区与连接控制。"""

    connect_requested = Signal()
    disconnect_requested = Signal()

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "connect_page_title", "connect_page_detail", parent=parent)
        self.serial_ports = []
        self.pcan_ports = []
        self._arm_thread_running = False
        self._motor_thread_running = False

        card_row = QtWidgets.QHBoxLayout()

        # 卡片 1：选择要连接的设备 & 型号
        card1 = HeaderCardWidget(self.t("card1"))

        select_row = QtWidgets.QHBoxLayout()
        select_row.setSpacing(40)
        select_row.addStretch(1)
        self.device_group = QtWidgets.QButtonGroup(self)
        self.device_group.setExclusive(True)
        self.device_buttons: dict[str, ToggleButton] = {}
        for key, text_key, icon in (
            ("arm", "arm_btn", FluentIcon.BOT),
            ("motor", "motor_btn", FluentIcon.PLUG_CONNECTED),
        ):
            btn = ToggleButton(self.t(text_key))
            btn.setIcon(fluent_icon(icon))
            btn.setMinimumSize(110, 36)
            select_row.addWidget(btn)
            self.device_group.addButton(btn)
            self.device_buttons[key] = btn
            self.register_i18n(btn, text_key)
        self.device_group.buttonToggled.connect(self._on_device_toggled)
        select_row.addStretch(1)
        card1.body_layout.addLayout(select_row)

        type_row = QtWidgets.QHBoxLayout()
        type_row.setSpacing(40)
        type_row.addStretch(1)
        self.device_type_group = QtWidgets.QButtonGroup(self)
        self.device_type_group.setExclusive(True)
        self.device_type_buttons: dict[str, ToggleButton] = {}
        for key, text_key in (
            ("dm", "dm_btn"),
            ("rs", "rs_btn"),
        ):
            btn = ToggleButton(self.t(text_key))
            btn.setMinimumSize(110, 36)
            type_row.addWidget(btn)
            self.device_type_group.addButton(btn)
            self.device_type_buttons[key] = btn
            self.register_i18n(btn, text_key)
        self.device_type_group.buttonToggled.connect(self._on_device_type_toggled)
        type_row.addStretch(1)
        card1.body_layout.addLayout(type_row)

        # 卡片 2：选择连接端口
        card2 = HeaderCardWidget(self.t("card2"))
        select_row2 = QtWidgets.QHBoxLayout()
        select_row2.setSpacing(60)
        self.card2_com_box = ComboBox()
        self.card2_com_box.setPlaceholderText(self.t("card2_com_box"))
        self.card2_com_box.currentTextChanged.connect(self._on_port_changed)
        select_row2.addWidget(self.card2_com_box)
        card2.body_layout.addLayout(select_row2)

        card_row.addWidget(card1, 2)
        card_row.addWidget(card2, 1)

        # 状态卡片行
        thread_state_row = QtWidgets.QHBoxLayout()
        thread_state_row.setSpacing(20)

        arm_thread_status_card = HeaderCardWidget(self.t("arm_thread_status_card"))
        arm_thread_status_row = QtWidgets.QHBoxLayout()
        arm_thread_status_row.setSpacing(12)
        self.arm_status_icon = FluentPicture(
            FluentIcon.DISMISS_CIRCLE, 26, success=False, parent=arm_thread_status_card
        )
        arm_thread_status_row.addWidget(self.arm_status_icon)
        self.arm_thread_status_label = make_label(
            self.t("thread_not_ready"), "bodyStrong", arm_thread_status_card
        )
        arm_thread_status_row.addWidget(self.arm_thread_status_label, 1)
        arm_thread_status_card.body_layout.addLayout(arm_thread_status_row)

        motor_thread_status_card = HeaderCardWidget(self.t("motor_thread_status_card"))
        motor_thread_status_row = QtWidgets.QHBoxLayout()
        motor_thread_status_row.setSpacing(12)
        self.motor_status_icon = FluentPicture(
            FluentIcon.DISMISS_CIRCLE, 26, success=False, parent=motor_thread_status_card
        )
        motor_thread_status_row.addWidget(self.motor_status_icon)
        self.motor_thread_status_label = make_label(
            self.t("thread_not_ready"), "bodyStrong", motor_thread_status_card
        )
        motor_thread_status_row.addWidget(self.motor_thread_status_label, 1)
        motor_thread_status_card.body_layout.addLayout(motor_thread_status_row)

        thread_state_row.addWidget(arm_thread_status_card, 1)
        thread_state_row.addWidget(motor_thread_status_card, 1)

        # 日志区（只读 + FluentScrollBar + 自适应拉伸）
        self.connect_log_area = self.create_log_area("connect_log_area", min_height=160)

        # 底部操作按钮
        self.connect_btn = Button()
        self.connect_btn.setText(self.t("connect"))
        self.connect_btn.setIcon(fluent_icon(FluentIcon.ARROW_COUNTERCLOCKWISE))
        self.connect_btn.clicked.connect(self._on_connect_clicked)

        self.scan_btn = Button()
        self.scan_btn.setText(self.t("scan_btn"))
        self.scan_btn.setIcon(fluent_icon(FluentIcon.FILTER))
        self.scan_btn.clicked.connect(self._on_scan_clicked)

        row = QtWidgets.QHBoxLayout()
        row.addStretch(1)
        row.addWidget(self.scan_btn)
        row.addWidget(self.connect_btn)
        row.setSpacing(60)
        row.addStretch(1)

        self.body.addLayout(card_row)
        self.body.addLayout(thread_state_row)
        self.body.addWidget(self.connect_log_area, 1)
        self.body.addLayout(row)

        for widget, key in (
            (card1, "card1"),
            (card2, "card2"),
            (self.card2_com_box, "card2_com_box"),
            (arm_thread_status_card, "arm_thread_status_card"),
            (motor_thread_status_card, "motor_thread_status_card"),
            (self.scan_btn, "scan_btn"),
        ):
            self.register_i18n(widget, key)

    def append_log(self, message: str) -> None:
        self.append_log_line(self.connect_log_area, message)

    def update_connection_state(self, connected: bool) -> None:
        if connected:
            self.connect_btn.setText(self.t("disconnect"))
            self.connect_btn.setIcon(fluent_icon(FluentIcon.ARROW_COUNTERCLOCKWISE_DASHES))
        else:
            self.connect_btn.setText(self.t("connect"))
            self.connect_btn.setIcon(fluent_icon(FluentIcon.ARROW_COUNTERCLOCKWISE))

    def update_arm_thread_status(self, running: bool) -> None:
        self._arm_thread_running = bool(running)
        self.arm_status_icon.icon = fluent_icon(
            FluentIcon.CHECKMARK_CIRCLE if running else FluentIcon.DISMISS_CIRCLE
        )
        self.arm_status_icon.success = bool(running)
        self.arm_status_icon.update()
        self.arm_thread_status_label.setText(
            self.t("thread_running" if running else "thread_not_ready")
        )

    def update_motor_thread_status(self, running: bool) -> None:
        self._motor_thread_running = bool(running)
        self.motor_status_icon.icon = fluent_icon(
            FluentIcon.CHECKMARK_CIRCLE if running else FluentIcon.DISMISS_CIRCLE
        )
        self.motor_status_icon.success = bool(running)
        self.motor_status_icon.update()
        self.motor_thread_status_label.setText(
            self.t("thread_running" if running else "thread_not_ready")
        )

    def retranslate(self) -> None:
        super().retranslate()
        any_connected = bool(
            self.appstate.get("arm_connected") or self.appstate.get("motor_connected")
        )
        self.update_connection_state(any_connected)
        self.update_arm_thread_status(self._arm_thread_running)
        self.update_motor_thread_status(self._motor_thread_running)

    def _on_device_toggled(self, btn, checked: bool) -> None:
        if not checked:
            return
        for key, button in self.device_buttons.items():
            if button is btn:
                self.appstate.set("selected_device", key)
                break

    def _on_device_type_toggled(self, btn, checked: bool) -> None:
        if not checked:
            return
        for key, button in self.device_type_buttons.items():
            if button is btn:
                self.appstate.set("selected_device_type", key)
                break

    def _on_port_changed(self, port_name: str) -> None:
        self.appstate.set("channel", port_name)

    def _on_scan_clicked(self) -> None:
        self.card2_com_box.clear()
        self.serial_ports, self.pcan_ports = get_ports(self.connect_log_area)
        if self.serial_ports:
            for serial_port in self.serial_ports:
                self.card2_com_box.addItem(f"{serial_port.device}")
                self.append_log(f"设备: {serial_port.device}, 描述: {serial_port.description}")
        if self.pcan_ports:
            for pcan_port in self.pcan_ports:
                pcan_name = pcan_port["channel"]
                self.card2_com_box.addItem(f"{pcan_name}")
                self.append_log(f"设备: {pcan_name}")

    def _on_connect_clicked(self) -> None:
        any_connected = bool(
            self.appstate.get("arm_connected") or self.appstate.get("motor_connected")
        )
        if any_connected:
            self.disconnect_requested.emit()
        else:
            self.connect_requested.emit()
