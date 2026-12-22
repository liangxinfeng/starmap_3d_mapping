"""Route driving keys for a visible embedded page without stealing text input."""
from PyQt5 import QtCore, QtWidgets, sip


class PageKeyboardFilter(QtCore.QObject):
    def __init__(self, page, *, keys, press, release, stop):
        super().__init__(page)
        self.page = page
        self.keys = set(keys)
        self.press = press
        self.release = release
        self.stop = stop
        self.held = set()
        self.app = QtWidgets.QApplication.instance()
        self.app.installEventFilter(self)

    def close(self):
        self.app.removeEventFilter(self)
        self.held.clear()

    def _stop(self):
        self.held.clear()
        self.stop()

    @staticmethod
    def _editing(widget):
        while isinstance(widget, QtWidgets.QWidget):
            if isinstance(widget, (QtWidgets.QLineEdit, QtWidgets.QTextEdit,
                                   QtWidgets.QPlainTextEdit, QtWidgets.QAbstractSpinBox,
                                   QtWidgets.QComboBox)):
                return True
            widget = QtWidgets.QWidget.parentWidget(widget)
        return False

    def eventFilter(self, watched, event):
        if sip.isdeleted(self.page):
            return False
        kind = event.type()
        if watched is self.page and kind in (QtCore.QEvent.Hide, QtCore.QEvent.Close):
            self._stop()
            return False
        if not self.page.isVisible():
            return False
        if kind == QtCore.QEvent.ApplicationDeactivate or (
                watched is QtWidgets.QWidget.window(self.page) and kind == QtCore.QEvent.WindowDeactivate):
            self._stop()
            return False
        if (not isinstance(watched, QtWidgets.QWidget) or
                QtWidgets.QWidget.window(watched) is not QtWidgets.QWidget.window(self.page)):
            return False
        if kind == QtCore.QEvent.FocusOut:
            self._stop()
            return False
        if kind not in (QtCore.QEvent.ShortcutOverride, QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease):
            return False
        key = event.key()
        if kind == QtCore.QEvent.KeyRelease and key in self.held:
            if not event.isAutoRepeat():
                self.held.discard(key)
                self.release(event)
            event.accept()
            return True
        if (self._editing(watched) or self._editing(self.app.focusWidget())) or event.modifiers() & (
                QtCore.Qt.ControlModifier | QtCore.Qt.AltModifier | QtCore.Qt.MetaModifier):
            return False
        if key not in self.keys and key != QtCore.Qt.Key_X:
            return False
        if kind == QtCore.QEvent.ShortcutOverride:
            event.accept()
            return True
        if kind == QtCore.QEvent.KeyPress:
            if not event.isAutoRepeat():
                if key == QtCore.Qt.Key_X:
                    self._stop()
                else:
                    self.held.add(key)
                    self.press(event)
            event.accept()
            return True
        # An unpaired release must not bubble into the page after a safety stop.
        event.accept()
        return True
