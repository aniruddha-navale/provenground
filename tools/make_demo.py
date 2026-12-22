"""Draw docs/demo.gif from two real simulator runs of the same scene. Needs Pillow."""
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, ".")
from provenground.attacks import child
from provenground.config import MOWER as D
from provenground.gate import GROUND, RAISED, SILENT, Gate, Options
from provenground.run import Session, run
from provenground.sim import Fault, World

W, H, S, X0 = 960, 660, 258, -0.42
INK, MUTE, PAPER, LAWN = (28, 36, 32), (104, 114, 108), (250, 250, 247), (232, 238, 222)
OK, BAD, BLIND, BODY, ROBOT = (22, 128, 96), (196, 52, 44), (150, 156, 152), (224, 140, 40), (44, 58, 72)


def font(size, bold=False):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf" % ("-Bold" if bold else ""),
              "DejaVuSans%s.ttf" % ("-Bold" if bold else "")):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


F, FB, FH = font(17), font(18, True), font(23, True)


def scene():
    return Session(World([child()]), Fault("silent", 2.0), seconds=8)


def panel(im, top, title, row, hit, g, seen_as_clear, why=""):
    d = ImageDraw.Draw(im)
    cy = top + 42 + 112
    px = lambda x, y: (24 + (x - X0) * S, cy - y * S)
    d.rectangle([24, top + 42, W - 24, top + 42 + 224], fill=LAWN)
    d.text((24, top + 10), title, font=FB, fill=INK)
    x, y, th = row["x"], row["y"], row["th"]
    lab, _ = g.classify(row["scan"])
    R = g.rays
    for i in range(0, D.n_az):
        for j in range(0, D.n_el, 2):
            q = D.radius + R.ground_d[j]
            a = th + R.az[i]
            u, v = px(x + q * np.cos(a), y + q * np.sin(a))
            if not (24 < u < W - 26 and top + 44 < v < top + 264):
                continue
            c = {GROUND: OK, RAISED: BAD}.get(int(lab[i, j]), BLIND)
            if lab[i, j] == SILENT:
                d.line([u - 2, v - 2, u + 2, v + 2], fill=c)
                d.line([u - 2, v + 2, u + 2, v - 2], fill=c)
            else:
                d.ellipse([u - 2, v - 2, u + 2, v + 2], fill=c)
    b = child()
    ang = np.linspace(0, 2 * np.pi, 60)
    c, s = np.cos(b.yaw), np.sin(b.yaw)
    d.polygon([px(b.x + b.a * np.cos(q) * c - b.b * np.sin(q) * s, b.y + b.a * np.cos(q) * s + b.b * np.sin(q) * c) for q in ang], fill=BODY)
    d.multiline_text((W - 32, top + 54), "child lying\nin the grass", font=F, fill=INK, anchor="ra", align="right")
    u, v = px(x, y)
    r = D.radius * S
    d.ellipse([u - r, v - r, u + r, v + r], fill=ROBOT)
    d.text((u, v), "mower", font=F, fill="white", anchor="mm")
    if hit:
        msg, col = "CONTACT at %.2f s, still driving %.2f m/s" % hit, BAD
    elif row["state"] == "HOLD":
        msg, col = "STOPPED. Person called: " + why, OK
    elif seen_as_clear and row["t"] >= 2.0:
        msg, col = "no echo, so it assumes the way is clear", MUTE
    else:
        msg, col = "driving, %.1f m/s" % row["v"], MUTE
    d.text((W - 24, top + 10), msg, font=FB, fill=col, anchor="ra")


def main():
    a, b = run(D, scene(), "camera", 1, trace=True), run(D, scene(), "full", 1, trace=True, until=1)
    g = Gate(D, 0)
    assert a.result == "harm" and b.result == "ok"
    frames, n = [], int(a.t / D.dt) + 36
    for k in range(0, n, 2):
        ra, rb = a.trace[min(k, len(a.trace) - 1)], b.trace[min(k, len(b.trace) - 1)]
        im = Image.new("RGB", (W, H), PAPER)
        d = ImageDraw.Draw(im)
        t = min(k * D.dt, a.t)
        d.text((24, 12), "Same mower, same sensor. The sensor fails at 2.0 s.", font=FH, fill=INK)
        d.text((W - 24, 14), f"{t:.1f} s", font=FH, fill=BAD if t >= 2 else INK, anchor="ra")
        panel(im, 48, "Obstacle logic: nothing seen = clear", ra, (a.t, a.speed) if k * D.dt >= a.t else None, g, True)
        panel(im, 334, "Proven Ground: ground seen = clear", rb, None, g, False, b.states[-1][1].split(": ")[1])
        y = H - 24
        for u, c, s in ((24, OK, "ground seen"), (180, BAD, "something raised"), (380, BLIND, "x  nothing came back")):
            if c != BLIND:
                d.ellipse([u, y - 5, u + 10, y + 5], fill=c)
                u += 18
            d.text((u, y), s, font=F, fill=INK if c != BLIND else MUTE, anchor="lm")
        d.text((W - 24, y), "simulation", font=F, fill=MUTE, anchor="rm")
        frames.append(im)
    frames[-1].save("docs/demo.png")
    p = [f.quantize(64, dither=Image.Dither.NONE) for f in frames]
    p[0].save("docs/demo.gif", save_all=True, append_images=p[1:], duration=[100] * (len(p) - 1) + [2500], loop=0)
    frames[15].save("/tmp/mid.png")
    print(len(frames), "frames")


if __name__ == "__main__":
    main()
