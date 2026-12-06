"""Parameter inputs that leave wheel scrolling to their containing page."""

from PySide6.QtCore import QPointF
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import QApplication, QAbstractScrollArea, QComboBox, QDoubleSpinBox, QSpinBox


class _PageScrollMixin:
    def wheelEvent(self, event):
        # Ignore even when focused: scrolling the editor must not edit a value.
        parent = self.parentWidget()
        while parent is not None:
            if isinstance(parent, QAbstractScrollArea):
                viewport = parent.viewport()
                forwarded = QWheelEvent(
                    QPointF(viewport.mapFromGlobal(event.globalPosition().toPoint())),
                    event.globalPosition(), event.pixelDelta(), event.angleDelta(),
                    event.buttons(), event.modifiers(), event.phase(), event.inverted(),
                    event.source(),
                )
                QApplication.sendEvent(viewport, forwarded)
                event.accept()
                return
            parent = parent.parentWidget()
        event.ignore()


class PageScrollComboBox(_PageScrollMixin, QComboBox):
    pass


class PageScrollDoubleSpinBox(_PageScrollMixin, QDoubleSpinBox):
    pass


class PageScrollSpinBox(_PageScrollMixin, QSpinBox):
    pass
