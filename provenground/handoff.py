"""Handing control to a person before the robot commits, and noticing when they look away."""
from __future__ import annotations

from dataclasses import dataclass

from .gate import SILENT

DRIVING, ASKING, GUIDED, HOLD = "DRIVING", "ASKING", "GUIDED", "HOLD"


@dataclass
class PersonInput:
    holding: bool = False      # the "I am watching" button is held down right now
    clear: bool = False        # "I looked, the ground there is fine"
    stop: bool = False
    reset: bool = False        # after a fault, at the machine


class Handoff:
    """ASKING starts the moment unproven ground enters the path, while the robot is still short of it.

    A person can let the robot creep over ground the sensor cannot see (a puddle, black tiles), but only
    while they keep holding the button, for a short distance, and never over a raised object or a drop.
    """
    HOLD_GRACE = 0.15          # s without the button before the robot stops
    PASS_LENGTH = 0.6          # m per permission
    NO_ANSWER = 10.0           # s

    def __init__(self, dev):
        self.dev, self.state = dev, DRIVING
        self.events = []       # (time, text)
        self._asked = self._last_hold = None
        self._left = 0.0
        self._was = PersonInput()
        self._clear_ticks = self._near_ticks = 0

    def _go(self, t, state, why):
        if state != self.state:
            self.events.append((round(t, 3), f"{self.state}->{state}: {why}"))
            self.state = state

    @property
    def waive_silent(self):
        return self.state == GUIDED

    def step(self, t, dec, person: PersonInput, v_now):
        """Return the speed limit this layer allows."""
        # "clear" and "reset" count only when freshly pressed, so a jammed or taped button does nothing.
        clear, reset = person.clear and not self._was.clear, person.reset and not self._was.reset
        self._was = PersonInput(person.holding, person.clear, person.stop, person.reset)
        if person.stop:
            self._go(t, HOLD, "person pressed stop")
        if dec.sensor_fault and self.state != HOLD:
            self._go(t, HOLD, dec.sensor_fault)
        if self.state == HOLD:
            if reset and not person.stop:
                self._go(t, DRIVING, "person checked the machine")
            return 0.0
        if self.state == DRIVING:
            self._near_ticks = self._near_ticks + 1 if dec.proven < self.dev.notice else 0
            if self._near_ticks >= 3:
                self._asked, self._near_ticks = t, 0
                self._go(t, ASKING, dec.ahead)
            return self.dev.cruise
        if self.state == ASKING:
            if clear and person.holding and dec.ahead_kind == SILENT:
                self._left, self._last_hold = self.PASS_LENGTH, t
                self._go(t, GUIDED, "person is watching and says it is clear")
                return self.dev.creep
            self._clear_ticks = self._clear_ticks + 1 if dec.proven >= self.dev.notice else 0
            if self._clear_ticks >= 10:
                self._clear_ticks = 0
                self._go(t, DRIVING, "ground proven again")
            elif t - self._asked > self.NO_ANSWER:
                self._go(t, HOLD, "nobody answered")
                return 0.0
            return self.dev.cruise
        # GUIDED
        if person.holding:
            self._last_hold = t
        elif t - self._last_hold > self.HOLD_GRACE:
            self._asked = t
            self._go(t, ASKING, "person let go or looked away")
            return 0.0
        self._left -= v_now * self.dev.dt
        if self._left <= 0:
            self._asked = t
            self._go(t, ASKING, "permission used up")
            return 0.0
        return self.dev.creep
