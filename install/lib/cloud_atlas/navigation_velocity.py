"""NavigationRosNode velocity logic from navigation V1.0.5.
The socket watchdog verifies the Atlas lease once per control tick.
"""
import math

MOVES = {
    'W': (1.0, 0.0, 0.0),
    'S': (-1.0, 0.0, 0.0),
    'Q': (0.0, 1.0, 0.0),
    'E': (0.0, -1.0, 0.0),
    'A': (0.0, 0.0, 1.0),
    'D': (0.0, 0.0, -1.0),
}

def vector(pressed,linear,angular):
    x_scale = 0.0
    y_scale = 0.0
    angular_scale = 0.0
    for key in pressed:
        dx, dy, da = MOVES[key]
        x_scale += dx
        y_scale += dy
        angular_scale += da

    translation_length = math.hypot(x_scale, y_scale)
    if translation_length > 1.0:
        x_scale /= translation_length
        y_scale /= translation_length
    angular_scale = max(-1.0, min(1.0, angular_scale))
    return x_scale*linear, y_scale*linear, angular_scale*angular


class NavigationVelocity:
    @property
    def _velocity(self):
        """Commanded velocity, i.e. the value the ramp last published."""
        return self._velocity_ramp.current

    @property
    def _velocity_active(self):
        return not self._velocity_ramp.idle

    def _publish_ramp_step_locked(self):
        """Advance the slew-rate limiter one tick and publish its output."""
        self._publish_velocity_values(self._velocity_ramp.step())

    def set_velocity(self, linear_x, linear_y, angular_z):
        """Request a velocity; the heartbeat ramps the command toward it.

        The target applies on this call, so a key press is never delayed, but
        the chassis sees the first limited increment instead of a step from zero.
        """
        values = (
            float(linear_x), float(linear_y), float(angular_z)
        )
        nonzero = any(abs(value) > 1e-6 for value in values)
        if nonzero or not self._velocity_ramp.idle:
            error = self.chassis_readiness.error()
            if error:
                self.halt(error)
                return
        release = False
        with self._velocity_lock:
            if nonzero and not self.owner.held:
                # Fail closed: publish zeros and keep the state inert.
                self._velocity_ramp.reset()
                self._publish_velocity_values((0.0, 0.0, 0.0))
                return
            self._velocity_ramp.set_target(*values)
            self._publish_ramp_step_locked()
            release = self._velocity_ramp.idle
        if release:
            # A zero request with an already-stopped ramp: hand the chassis
            # back.  A ramped stop keeps the lease until the command reaches
            # zero, which the heartbeat does.
            self.owner.release()

    def stop(self):
        """Request a smooth stop (normal key release)."""
        self.set_velocity(0.0, 0.0, 0.0)

    def tick_velocity(self):
        """Advance the ramp one control period and publish the commanded value.

        This is the heartbeat's body; it stops publishing once the command and
        the request are both zero and hands the chassis back at that point.
        """
        release = False
        error = ''
        with self._velocity_lock:
            if self._velocity_ramp.idle:
                # Nothing to ramp: stay quiet instead of re-publishing zero.
                return
            error = self.chassis_readiness.error()
            if error:
                self._velocity_ramp.reset()
                self._publish_velocity_values((0.0, 0.0, 0.0))
            else:
                self._publish_ramp_step_locked()
            release = self._velocity_ramp.idle
        if release:
            # The ramp has just reached zero, so the stop is complete.
            self.owner.release()

        if error:
            self.halt(error)


