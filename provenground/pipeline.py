"""Gate + handoff + permit issuing, one call per tick. This is the piece to reuse on another robot."""
from .gate import Gate, Options
from .handoff import Handoff, PersonInput
from .motor import MotorGuard, PermitIssuer


class ProvenGround:
    def __init__(self, dev, key: bytes, seed=None, opt: Options | None = None):
        self.dev = dev
        self.gate = Gate(dev, seed, opt)
        self.handoff = Handoff(dev)
        self.issuer = PermitIssuer(key)
        self._v_prev, self._cmd_prev = 0.0, 0.0
        self.blink_next = self._was_reset = False
        self.last = None

    def step(self, t, scan, v_req, w_req, v_now, person=None, blinked=False, pose=None):
        person = person or PersonInput()
        if person.reset and not self._was_reset and self.handoff.state == "HOLD":
            self.gate.reset()
        self._was_reset = person.reset
        self.gate.check_brakes(self._cmd_prev, self._v_prev, v_now)
        dec = self.gate.check(t, scan, v_req, w_req, v_now, blinked, self.handoff.waive_silent, pose)
        limit = self.handoff.step(t, dec, person, v_now)
        v = min(dec.v, limit)
        w = dec.w * (v / dec.v) if dec.v > 1e-6 else (dec.w if limit > 0 else 0.0)
        self._v_prev, self._cmd_prev = v_now, v
        self.blink_next, self.last = dec.blink_next, dec
        return self.issuer.issue(t, v, w)
