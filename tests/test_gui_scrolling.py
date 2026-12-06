"""Wheel input scrolls the page rather than editing focused parameters."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import QApplication, QWidget, QVBoxLayout, QScrollArea
from navprobe.ui.inputs import PageScrollComboBox, PageScrollDoubleSpinBox, PageScrollSpinBox


class ParameterScrollingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_focused_parameters_keep_values_while_page_scrolls(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        widgets = [PageScrollComboBox(), PageScrollDoubleSpinBox(), PageScrollSpinBox()]
        widgets[0].addItems(['first', 'second', 'third'])
        widgets[0].setCurrentIndex(1)
        for widget in widgets[1:]:
            widget.setValue(5)
        for widget in widgets:
            layout.addWidget(widget)
        layout.addSpacing(1400)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        scroll.resize(500, 350)
        scroll.show()
        self.app.processEvents()
        try:
            for widget in widgets:
                for focused in (False, True):
                    with self.subTest(widget=type(widget).__name__, focused=focused):
                        scroll.verticalScrollBar().setValue(0)
                        widget.setFocus() if focused else widget.clearFocus()
                        self.app.processEvents()
                        value = widget.currentIndex() if widget is widgets[0] else widget.value()
                        position = widget.mapTo(scroll, widget.rect().center())
                        event = QWheelEvent(QPointF(position), QPointF(widget.mapToGlobal(widget.rect().center())),
                            QPoint(), QPoint(0, -120), Qt.MouseButton.NoButton,
                            Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
                        QApplication.sendEvent(widget, event)
                        self.app.processEvents()
                        self.assertEqual(widget.currentIndex() if widget is widgets[0] else widget.value(), value)
                        self.assertGreater(scroll.verticalScrollBar().value(), 0)
        finally:
            scroll.close()
            scroll.deleteLater()
            self.app.processEvents()
