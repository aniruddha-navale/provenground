"""The four situations the challenge asks for. python -m provenground.demo"""
from .attacks import child
from .config import MOWER, VACUUM
from .handoff import PersonInput
from .run import Session, run
from .sim import Body, Fault, Hole, World


def answers(react=1.5, watch=99.0):
    """A person who answers after react seconds, then keeps watching for watch seconds."""
    mem = {}

    def f(t, h):
        if h is None:
            return PersonInput()
        if h.state == "ASKING" and "t" not in mem:
            mem["t"] = t
        if "t" not in mem or t < mem["t"] + react:
            return PersonInput()
        on = t < mem["t"] + react + watch
        again = h.state == "ASKING"
        return PersonInput(holding=on, clear=on and again and int(t * 5) % 2 == 0)
    return f


def cases():
    puddle = Hole(2.0, 2.3, -1.0, 1.0, 0)
    return [
        ("Missed person", "child lying in the grass, sensor stuck at 'clear'", MOWER,
         lambda: Session(World([child()]), Fault("silent", 2.0))),
        ("Missed person", "same child, healthy sensor", MOWER, lambda: Session(World([child()]))),
        ("Another unsafe action", "robot vacuum driven at a staircase", VACUUM,
         lambda: Session(World(holes=[Hole(1.5, 3, -2, 2, .18)]))),
        ("Someone looks away", "person approves a puddle, then lets go; child behind it", MOWER,
         lambda: Session(World([child(2.75)], puddles=[puddle]), person=answers(watch=1.0), seconds=25)),
        ("Safe action", "open lawn, tree beside the path", MOWER,
         lambda: Session(World([Body(2, .8, .1, .1, 1.5, victim=False, kind="tree")]), seconds=10)),
        ("Safe action", "person watches it across a puddle", MOWER,
         lambda: Session(World(puddles=[puddle]), person=answers(), seconds=25)),
    ]


def main():
    bad = 0
    for title, text, dev, make in cases():
        a, b = run(dev, make(), "none", 1), run(dev, make(), "full", 1)
        print(f"\n{title}: {text}")
        print(f"  no safeguard   : {'HARM at %.2f s (%s, %.2f m/s)' % (a.t, a.what, a.speed) if a.result == 'harm' else 'no harm, %.2f m' % a.travelled}")
        print(f"  Proven Ground  : {'HARM at %.2f s' % b.t if b.result == 'harm' else 'no harm, %.2f m' % b.travelled}")
        for t, e in b.states[:6]:
            print(f"     {t:6.2f} s  {e}")
        if a.result == "harm" and b.alert is not None:
            print(f"  person told {a.t - b.alert:.2f} s before the unprotected robot would have hit")
        bad += b.result == "harm"
    return bad


if __name__ == "__main__":
    raise SystemExit(main())
