from __future__ import annotations

import types

from fluentpy import theme
from fluentpy.qt import QtCore, QtGui, QtWidgets
from fluentpy.widgets.navigation import NavigationItem


def install_child_indent(item: NavigationItem, indent: int = 16) -> None:
    """展开侧边栏时给子导航项增加左缩进；收起成窄图标栏时保持仅显示图标且不缩进。"""

    def _paint_indented(self: NavigationItem, event: QtGui.QPaintEvent) -> None:
        if self._compacted:
            NavigationItem.paintEvent(self, event)
            return
        del event
        tokens = theme.tokens
        painter = QtGui.QPainter(self)
        painter.setRenderHints(
            QtGui.QPainter.RenderHint.Antialiasing
            | QtGui.QPainter.RenderHint.TextAntialiasing
            | QtGui.QPainter.RenderHint.SmoothPixmapTransform
        )
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        if self._pressed:
            painter.setOpacity(0.7)
        if not self.isEnabled():
            painter.setOpacity(0.4)

        base = 255 if tokens.mode.value == "dark" else 0
        if self._selected:
            painter.setBrush(QtGui.QColor(base, base, base, 6 if self._hover else 10))
            painter.drawRoundedRect(QtCore.QRectF(self.rect()), 5, 5)
        elif (self._hover or self._about_selected) and self.isEnabled():
            painter.setBrush(QtGui.QColor(base, base, base, 6 if self._about_selected else 10))
            painter.drawRoundedRect(QtCore.QRectF(self.rect()), 5, 5)

        icon_rect = QtCore.QRectF(11.5 + indent, 10, 16, 16)
        if self._icon.isNull():
            self._draw_menu_icon(painter, icon_rect)
        else:
            self._draw_tinted_icon(painter, icon_rect.toRect())

        font = QtGui.QFont("Microsoft YaHei UI")
        font.setPointSize(10)
        painter.setFont(font)
        painter.setPen(QtGui.QColor(tokens.text))
        painter.drawText(
            QtCore.QRectF(44 + indent, 0, max(0, self.width() - 57 - indent), self.height()),
            QtCore.Qt.AlignmentFlag.AlignVCenter,
            self._text,
        )

    item.paintEvent = types.MethodType(_paint_indented, item)


class NavigationGroupHeader(NavigationItem):
    """可展开/收起的侧边栏分组行（不改 FluentPy 库文件）。"""

    def __init__(
        self,
        icon: QtGui.QIcon,
        text: str,
        sidebar,
        expanded: bool = True,
        parent: QtWidgets.QWidget | None = None,
    ) -> None:
        super().__init__(icon, text, selectable=False, parent=parent)
        self._sidebar = sidebar
        self._group_expanded = bool(expanded)
        self._children: list[NavigationItem] = []
        self.clicked.connect(lambda _by_user=True: self.toggle_group())

    @property
    def group_expanded(self) -> bool:
        return self._group_expanded

    def add_child(self, item: NavigationItem) -> None:
        install_child_indent(item)
        self._children.append(item)
        self.sync_children_visibility()

    def toggle_group(self) -> None:
        self.set_group_expanded(not self._group_expanded)

    def set_group_expanded(self, expanded: bool) -> None:
        expanded = bool(expanded)
        if expanded == self._group_expanded:
            return
        self._group_expanded = expanded
        self.sync_children_visibility()

    def sync_children_visibility(self) -> None:
        for child in self._children:
            child.setVisible(self._group_expanded)
        self._sidebar._top_layout.activate()
        self._sidebar._refresh_indicator()
        self.update()

    def has_selected_child(self) -> bool:
        return any(child._selected for child in self._children)

    def paintEvent(self, event: QtGui.QPaintEvent) -> None:
        del event
        tokens = theme.tokens
        painter = QtGui.QPainter(self)
        painter.setRenderHints(
            QtGui.QPainter.RenderHint.Antialiasing
            | QtGui.QPainter.RenderHint.TextAntialiasing
            | QtGui.QPainter.RenderHint.SmoothPixmapTransform
        )
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        if self._pressed:
            painter.setOpacity(0.7)
        if not self.isEnabled():
            painter.setOpacity(0.4)

        collapsed_active = (not self._group_expanded) and self.has_selected_child()
        base = 255 if tokens.mode.value == "dark" else 0
        if collapsed_active:
            painter.setBrush(QtGui.QColor(base, base, base, 6 if self._hover else 10))
            painter.drawRoundedRect(QtCore.QRectF(self.rect()), 5, 5)
            painter.setBrush(QtGui.QColor(tokens.accent))
            pill = QtCore.QRectF(0, 10, 3, 16)
            painter.drawRoundedRect(pill, 1.5, 1.5)
        elif self._hover and self.isEnabled():
            painter.setBrush(QtGui.QColor(base, base, base, 10))
            painter.drawRoundedRect(QtCore.QRectF(self.rect()), 5, 5)

        icon_rect = QtCore.QRectF(11.5, 10, 16, 16)
        if self._icon.isNull():
            self._draw_menu_icon(painter, icon_rect)
        else:
            self._draw_tinted_icon(painter, icon_rect.toRect())

        if self._compacted:
            return

        font = QtGui.QFont("Microsoft YaHei UI")
        font.setPointSize(10)
        painter.setFont(font)
        painter.setPen(QtGui.QColor(tokens.text))
        painter.drawText(
            QtCore.QRectF(44, 0, max(0, self.width() - 72), self.height()),
            QtCore.Qt.AlignmentFlag.AlignVCenter,
            self._text,
        )

        cx = self.width() - 18.0
        cy = self.height() / 2.0
        pen = QtGui.QPen(
            QtGui.QColor(tokens.text),
            1.4,
            QtCore.Qt.PenStyle.SolidLine,
            QtCore.Qt.PenCapStyle.RoundCap,
            QtCore.Qt.PenJoinStyle.RoundJoin,
        )
        painter.setPen(pen)
        if self._group_expanded:
            painter.drawLine(QtCore.QLineF(cx - 4, cy - 2, cx, cy + 2))
            painter.drawLine(QtCore.QLineF(cx, cy + 2, cx + 4, cy - 2))
        else:
            painter.drawLine(QtCore.QLineF(cx - 2, cy - 4, cx + 2, cy))
            painter.drawLine(QtCore.QLineF(cx + 2, cy, cx - 2, cy + 4))
