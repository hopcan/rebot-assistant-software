from __future__ import annotations

from fluentpy import (
    ComboBox,
    FluentScrollBar,
    HeaderCardWidget,
    LineEdit,
    TextEdit,
)
from fluentpy.qt import QtCore, QtGui, QtWidgets
from fluentpy.widgets.navigation import NavigationItem

from core.app_state import AppState
from core.i18n import translate

# 控件类型 -> 设置文字函数 的映射字典
WIDGET_TEXT_SETTERS = {
    HeaderCardWidget:          lambda w, text: w.set_title(text),
    NavigationItem:            lambda w, text: w.setText(text),
    ComboBox:                  lambda w, text: w.setPlaceholderText(text),
    TextEdit:                  lambda w, text: w.setPlaceholderText(text),
    LineEdit:                  lambda w, text: w.setPlaceholderText(text),
    QtWidgets.QLabel:          lambda w, text: w.setText(text),
    QtWidgets.QAbstractButton: lambda w, text: w.setText(text),
}


def set_widget_text(widget, text: str) -> None:
    """根据控件类型查找并调用对应的写文字函数。"""
    for cls in type(widget).__mro__:
        setter = WIDGET_TEXT_SETTERS.get(cls)
        if setter is not None:
            setter(widget, text)
            return
    raise TypeError(f"未配置该控件的写文字方式: {type(widget).__name__}")


def make_caption(text: str, *, muted: bool = False, heading: bool = False) -> QtWidgets.QLabel:
    label = QtWidgets.QLabel(text)
    label.setWordWrap(True)
    if muted:
        label.setObjectName("muted")
    if heading:
        label.setStyleSheet("font-size:25px;font-weight:600;")
    return label


def make_label(text: str, role: str = "", parent=None) -> QtWidgets.QLabel:
    widget = QtWidgets.QLabel(text, parent)
    widget.setObjectName(role)
    widget.setWordWrap(True)
    widget.setTextFormat(QtCore.Qt.TextFormat.PlainText)
    widget.setMinimumWidth(0)
    return widget


class BasePage(QtWidgets.QScrollArea):
    """所有功能页面的公共滚动页基类，内置主题背景与多语言刷新机制。"""

    def __init__(self, appstate: AppState, title_key: str, detail_key: str, parent=None):
        super().__init__(parent)
        self.appstate = appstate
        self._i18n_widgets: dict[QtWidgets.QWidget, str] = {}

        self.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.setWidgetResizable(True)
        self.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollBar(FluentScrollBar(parent=self))
        self.setStyleSheet("QScrollArea {border:none;}")
        self.viewport().setAutoFillBackground(True)
        self.viewport().setBackgroundRole(QtGui.QPalette.ColorRole.Window)

        self._content = QtWidgets.QWidget()
        self._content.setAutoFillBackground(True)
        self._content.setBackgroundRole(QtGui.QPalette.ColorRole.Window)
        self.setWidget(self._content)

        self.body = QtWidgets.QVBoxLayout(self._content)
        self.body.setContentsMargins(28, 24, 28, 24)
        self.body.setSpacing(18)

        self.title_label = make_caption(self.t(title_key), heading=True)
        self.detail_label = make_caption(self.t(detail_key), muted=True)
        self.body.addWidget(self.title_label)
        self.body.addWidget(self.detail_label)
        self.register_i18n(self.title_label, title_key)
        self.register_i18n(self.detail_label, detail_key)

    def t(self, key: str) -> str:
        return translate(self.appstate.get("language"), key)

    def register_i18n(self, widget: QtWidgets.QWidget, key: str) -> None:
        self._i18n_widgets[widget] = key

    def create_sim_view_card(self, min_height: int = 460) -> tuple[HeaderCardWidget, QtWidgets.QVBoxLayout]:
        """创建一个带 OpenGL 占位槽的仿真视图卡片，返回 (card, slot_layout)。"""
        sim_view_card = HeaderCardWidget(self.t("sim_view_card"))
        sim_view_card.header_widget.setFixedHeight(52)
        sim_view_card.view.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )
        sim_slot = QtWidgets.QWidget()
        sim_slot.setMinimumHeight(min_height)
        sim_slot_layout = QtWidgets.QVBoxLayout(sim_slot)
        sim_slot_layout.setContentsMargins(0, 0, 0, 0)
        sim_view_card.body_layout.addWidget(sim_slot)
        self.register_i18n(sim_view_card, "sim_view_card")
        return sim_view_card, sim_slot_layout

    def add_sim_view_section(
        self, min_height: int = 460
    ) -> tuple[HeaderCardWidget, QtWidgets.QVBoxLayout, QtWidgets.QHBoxLayout]:
        """添加标准水平 3:1 仿真布局（左侧仿真窗口占 3/4，右侧弹簧占 1/4）。"""
        sim_card, sim_slot_layout = self.create_sim_view_card(min_height=min_height)
        sim_row = QtWidgets.QHBoxLayout()
        sim_row.setSpacing(16)
        sim_row.addStretch(1)
        sim_row.addWidget(sim_card, 3)
        self.body.addLayout(sim_row, 1)
        return sim_card, sim_slot_layout, sim_row

    def create_log_area(self, placeholder_key: str, *, min_height: int = 160) -> TextEdit:
        """创建统一风格的只读日志区（带 FluentScrollBar，支持自适应拉伸与智能滚底）。"""
        area = TextEdit()
        area.setReadOnly(True)
        area.setPlaceholderText(self.t(placeholder_key))
        area.setMinimumHeight(min_height)
        area.setVerticalScrollBar(FluentScrollBar(parent=area))
        area.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.register_i18n(area, placeholder_key)
        return area

    @staticmethod
    def append_log_line(area: TextEdit, message: str) -> None:
        """追加一行日志：原本在底部时自动滚到最新行，用户手动上翻时不强行拉回。"""
        sb = area.verticalScrollBar()
        prev_val = sb.value()
        at_bottom = prev_val >= sb.maximum() - 4
        area.append(message)
        if at_bottom:
            sb.setValue(sb.maximum())
        else:
            sb.setValue(prev_val)

    def retranslate(self) -> None:
        for widget, key in self._i18n_widgets.items():
            set_widget_text(widget, self.t(key))
