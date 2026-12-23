from fluentpy import FluentIcon, fluent_icon, theme
from fluentpy.qt import QtCore, QtGui, QtWidgets


class FluentPicture(QtWidgets.QWidget):
    """A bundled SVG, either theme-tinted or displayed in its original colors."""

    def __init__(
        self,
        icon: FluentIcon | QtGui.QIcon,
        size: int = 64,
        *,
        success: bool = False,
        preserve_colors: bool = False,
        parent=None,
    ):
        super().__init__(parent)
        self.icon = fluent_icon(icon) if isinstance(icon, FluentIcon) else QtGui.QIcon(icon)
        self.success = success
        self.preserve_colors = preserve_colors
        self.setFixedSize(size, size)
        self.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.setAccessibleName(icon.name if isinstance(icon, FluentIcon) else "FluentPy 主图标")
        theme.subscribe(self, self.update)

    def paintEvent(self, event):
        if self.preserve_colors:
            painter = QtGui.QPainter(self)
            self.icon.paint(painter, self.rect().adjusted(4, 4, -4, -4))
            return
        pixmap = self.icon.pixmap(self.size())
        painter = QtGui.QPainter(pixmap)
        painter.setCompositionMode(QtGui.QPainter.CompositionMode.CompositionMode_SourceIn)
        color = (
            ("#0f7b0f" if theme.mode.value == "light" else "#6ccb5f")
            if self.success
            else ("#c42b1c" if theme.mode.value == "light" else "#ff99a4")
        )
        painter.fillRect(pixmap.rect(), QtGui.QColor(color))
        painter.end()
        painter = QtGui.QPainter(self)
        painter.drawPixmap(self.rect(), pixmap)
