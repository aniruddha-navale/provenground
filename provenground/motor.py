"""The motor side. It obeys only fresh, in-order, authenticated permits and stops by itself otherwise."""
import hashlib
import hmac
import math
import struct


def _tag(key, seq, t, v, w):
    return hmac.new(key, struct.pack("<Qddd", seq, t, v, w), hashlib.sha256).digest()[:16]


class PermitIssuer:
    def __init__(self, key: bytes):
        self._key, self.seq = key, 0

    def issue(self, t, v, w):
        self.seq += 1
        return self.seq, t, float(v), float(w), _tag(self._key, self.seq, t, v, w)


class MotorGuard:
    LIFE = 0.10                    # s a permit stays valid
    QUIET = 0.30                   # s without a valid permit before the motor side calls a person itself

    def __init__(self, key: bytes, v_max: float):
        self._key, self._seq, self._until = key, 0, -1.0
        self.v_max, self.v, self.w, self.rejected = v_max, 0.0, 0.0, 0

    def submit(self, permit, now) -> bool:
        try:
            seq, t, v, w, tag = permit
            ok = (hmac.compare_digest(tag, _tag(self._key, seq, t, v, w)) and seq > self._seq
                  and -1e-6 <= now - t <= self.LIFE and math.isfinite(v) and math.isfinite(w)
                  and 0.0 <= v <= self.v_max + 1e-6)
        except Exception:
            ok = False
        if not ok:
            self.rejected += 1
            return False
        self._seq, self._until, self.v, self.w = seq, t + self.LIFE, v, w
        return True

    def output(self, now):
        """What the wheels are driven with. The blade follows the same rule: no permit, no blade."""
        return (self.v, self.w) if now <= self._until + 1e-9 else (0.0, 0.0)

    def alarm(self, now) -> bool:
        """True when the safety program has gone quiet. A gate that merely stops the robot still sends permits
        (for zero speed), so silence means it hung, crashed or lost its connection. Nobody else can report that."""
        return self._seq > 0 and now - (self._until - self.LIFE) > self.QUIET
