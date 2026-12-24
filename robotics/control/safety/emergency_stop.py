"""Emergency stop state machine with command watchdog."""
from __future__ import annotations

import numpy as np

NORMAL = "NORMAL"
SOFT_STOP = "SOFT_STOP"
HARD_STOP = "HARD_STOP"


class EmergencyStop:
    """Three-state stop logic gating velocity commands.

    - ``trigger(reason, hard=True/False)`` latches SOFT_STOP / HARD_STOP.
    - the watchdog auto-triggers a soft stop when no valid command arrives
      within ``watchdog_timeout`` seconds.
    - soft stops release with :meth:`release`; hard stops require
      :meth:`reset` (operator acknowledgement).
    """

    def __init__(self, watchdog_timeout=0.5):
        import time
        if watchdog_timeout <= 0:
            raise ValueError("watchdog_timeout must be positive")
        self.watchdog_timeout = float(watchdog_timeout)
        self.state = NORMAL
        self.reasons = []
        self._last_command_time = time.monotonic()
        self._has_seen_time = False
        self._clock = time.monotonic

    def trigger(self, reason, hard=False):
        """Latch a stop with the given reason."""
        if reason not in self.reasons:
            self.reasons.append(str(reason))
        self.state = HARD_STOP if hard else SOFT_STOP

    def _now(self):
        return self._clock()

    def update_watchdog(self, command_valid=True, now=None):
        """Call once per cycle; returns True when a stop was auto-triggered.

        The last-seen timestamp only advances when ``command_valid`` is True;
        ``now`` overrides the wall clock (for tests / simulated time).
        """
        current = self._now() if now is None else float(now)
        if not self._has_seen_time:
            self._last_command_time = current
            self._has_seen_time = True
        if command_valid:
            self._last_command_time = current
        if self.state == NORMAL and \
                (current - self._last_command_time) > self.watchdog_timeout:
            self.trigger("watchdog timeout")
            return True
        return False

    def gate(self, v, omega):
        """Pass the (v, omega) command through or zero it depending on state."""
        if self.state == NORMAL:
            return float(v), float(omega)
        return 0.0, 0.0

    def release(self):
        """Release a soft stop (no-op for hard stops)."""
        if self.state == SOFT_STOP:
            self.state = NORMAL
            self.reasons = []
            self._last_command_time = self._now()
        return self.state

    def reset(self):
        """Operator acknowledgement releasing any stop."""
        self.state = NORMAL
        self.reasons = []
        self._last_command_time = self._now()
        return self.state

    @property
    def is_active(self):
        return self.state != NORMAL
