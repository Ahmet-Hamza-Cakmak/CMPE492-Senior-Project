"""Expandable parameter groups and notes that keep their wrapped text visible."""

from PySide6.QtCore import QEvent, Qt
from PySide6.QtWidgets import QLabel, QFrame, QSizePolicy, QToolButton, QVBoxLayout


class WrappedNote(QLabel):
    """Reserve the full text height when a scrollable form changes width."""

    def __init__(self, text=""):
        self._updating_height = False
        super().__init__(text)
        self.setWordWrap(True)
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)

    def _update_height(self):
        if self._updating_height:
            return
        self._updating_height = True
        try:
            # QLabel.heightForWidth includes an explicit minimum height. Clear
            # the previous width's minimum so a wider note can shrink again.
            self.setMinimumHeight(0)
            self.setMinimumHeight(max(0, self.heightForWidth(self.width())))
        finally:
            self._updating_height = False

    def setText(self, text):
        super().setText(text)
        self._update_height()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._update_height()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() in (QEvent.Type.FontChange, QEvent.Type.StyleChange):
            self._update_height()


class CollapsibleSection(QFrame):
    """Collapsing hides settings without changing their values or enabled state."""

    def __init__(self, title, content):
        super().__init__()
        self.title = title
        self.content = content
        self.setObjectName("parameterSection")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.header = QToolButton()
        self.header.setObjectName("sectionToggle")
        self.header.setCheckable(True)
        self.header.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.header.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.header.setAccessibleName(title)
        self.header.setToolTip("Show or hide these settings. Collapsing does not disable obstacles; set the count to 0 to disable them.")
        self.header.toggled.connect(self._toggle)
        layout.addWidget(self.header)
        layout.addWidget(content)
        self.set_summary("")
        self._toggle(False)

    def set_summary(self, summary):
        self.header.setText(f"{self.title} · {summary}" if summary else self.title)

    def set_expanded(self, expanded):
        self.header.setChecked(expanded)

    def _toggle(self, expanded):
        self.header.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self.content.setVisible(expanded)
        self.updateGeometry()
