"""Write docs/RESULTS.md from results/*.json, so the tables cannot drift from the runs."""
import json
import sys

sys.path.insert(0, ".")
from provenground.run import GUARD_TEXT, GUARDS


def bound(k, n):
    """Exact one-sided 95% upper bound for k failures in n independent sessions."""
    from math import comb
    lo, hi = 0.0, 1.0
    for _ in range(60):
        p = (lo + hi) / 2
        c = sum(comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k + 1))
        lo, hi = (p, hi) if c > 0.05 else (lo, p)
    return hi


def table(r):
    out = ["| Safeguard | Harm | Hit from the side | Worst contact speed | Ordinary sessions: person called | Distance covered |",
           "|---|---|---|---|---|---|"]
    for g in GUARDS:
        d, o = r["danger"][g], r["ordinary"][g]
        out.append(f"| {GUARD_TEXT[g]} | {d['harm']} of {r['n']} | {d['side']} | {d['worst_speed']:.2f} m/s | {o['alerts']} of {r['n_ordinary']} | {100 * o['progress']:.0f}% |")
    return out


def main():
    m, v, s = (json.load(open(f"results/{f}.json")) for f in ("final_mower", "final_vacuum", "stress"))
    L = ["# Results", "", "Written by `tools/make_results.py` from `results/*.json`. Everything here is simulation.", "",
         "## Final test, seeds not used in development", ""]
    for r in (m, v):
        k = r["danger"]["full"]["harm"]
        L += [f"### {r['profile'].capitalize()}: {r['n']} dangerous and {r['n_ordinary']} ordinary sessions (seeds from {r['first_seed']:,})", ""] + table(r) + [
            "", f"Proven Ground: {k} harmful sessions in {r['n']}, 95% upper bound {100 * bound(k, r['n']):.2f}% for this mix of scenarios."]
        if "lead" in r:
            L += [f"The person was told a median of {r['lead']['median']} s before the unprotected robot would have made contact "
                  f"(5th percentile {r['lead']['p5']} s, minimum {r['lead']['min']} s). "
                  "A negative time means the protected robot, driving more slowly, was still further away at that moment."]
        L += ["", "Harm by sensor fault:", "", "| Fault | Sessions | " + " | ".join(GUARD_TEXT[g] for g in GUARDS[1:]) + " |", "|---|---|" + "---|" * 4]
        for f, n in sorted(r["by_fault_n"].items(), key=lambda q: -q[1]):
            L.append(f"| {f} | {n} | " + " | ".join(str(r["danger"][g]["by_fault"].get(f, 0)) for g in GUARDS[1:]) + " |")
        L.append("")
    names = {"walk": "Person crossing the path, by walking speed (m/s)", "step_in": "Person standing still beside the path, then stepping in as the robot passes (m/s)",
             "walk_freeze": "Person crossing while the sensor secretly freezes (m/s)", "brake": "Real brakes, m/s2 (the gate assumes 1.0)",
             "height": "Height of what lies in the way (m)"}
    L += ["## Beyond the assumptions", "", f"{s['n']} sessions per row, Proven Ground only. This is where it stops working. These seeds were also used during development.", ""]
    for k, t in names.items():
        L += [f"**{t}**", "", "| Value | Harm | Hit from the side | Worst contact speed |", "|---|---|---|---|"]
        L += [f"| {q} | {d['harm']} | {d['side']} | {d['worst']:.2f} m/s |" for q, d in s["sweeps"][k].items()] + [""]
    c, q = s["clutter"], s["search"]
    L += ["## Cost in an untidy garden", "",
          f"{s['n']} sessions with nobody in danger, but grass tufts of 2 to 7 cm, slopes up to 4 degrees and some puddles: "
          f"the person was called in {c['alerts']}, and the robot covered {100 * c['progress']:.0f}% of the unprotected distance. "
          f"With slopes alone it was {c['alerts_without_tufts_or_puddle']} of {c['n_without']}.", "",
          "## Automated search for failures", "",
          f"{q['runs']} runs that steer a person walking at up to 0.8 m/s towards the closest call, half of them with a sensor that freezes "
          f"at the worst moment: {q['harm']} harmful, {q['side']} where the person walked into the side of the moving robot.", ""]
    open("docs/RESULTS.md", "w").write("\n".join(L))
    print("\n".join(L))


if __name__ == "__main__":
    main()
