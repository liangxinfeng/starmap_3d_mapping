"""NavigationWindow keyboard logic from navigation V1.0.5. No navigation goals."""
import math
import time
from PyQt5 import QtCore

class NavigationKeys(QtCore.QObject):
    MOVES = {
        QtCore.Qt.Key_W: (1.0, 0.0, 0.0),
        QtCore.Qt.Key_S: (-1.0, 0.0, 0.0),
        QtCore.Qt.Key_Q: (0.0, 1.0, 0.0),
        QtCore.Qt.Key_E: (0.0, -1.0, 0.0),
        QtCore.Qt.Key_A: (0.0, 0.0, 1.0),
        QtCore.Qt.Key_D: (0.0, 0.0, -1.0),
    }

    def _schedule_release_flush(self):
        """Arm the single-shot timer for the earliest pending key release."""
        deadline = self._key_filter.next_deadline()
        if deadline is None:
            self._release_timer.stop()
            return
        delay_ms = max(
            1, int(math.ceil((deadline - time.monotonic()) * 1000.0)))
        self._release_timer.start(delay_ms)

    def _flush_pending_release(self):
        if self._key_filter.expire():
            self._key_diag.log(
                'expire',
                pressed=sorted(int(key) for key in self._key_filter.pressed_keys()),
            )
            self._apply_pressed_motion()
        self._schedule_release_flush()

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in self.MOVES:
            self._key_diag.log(
                'press', key=int(event.key()), autorepeat=False,
                pending=self._key_filter.pending_count)
            self._key_filter.press(event.key())
            self._apply_pressed_motion()
            event.accept()
            return

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in self.MOVES:
            self._key_diag.log(
                'release', key=int(event.key()), autorepeat=False,
                pending=self._key_filter.pending_count)
            if self._key_filter.release(event.key()):
                self._schedule_release_flush()
            self._apply_pressed_motion()
            event.accept()
            return

    def _apply_pressed_motion(self):
        # Transfer the exact pressed set. Only the watchdog computes a velocity.
        active = {chr(int(k)) for k in self._key_filter.pressed_keys()}
        before = set(self.pressed)
        for key in before - active:
            self.pressed.pop(key, None)
            self.scans.pop(key, None)
        for key in active - before:
            self.pressed[key] = time.monotonic()
        if before != active:
            self.light()
            self.transmit()

