"""python -m provenground.evaluate --n 1000 --first 1 --out results/dev.json"""
import argparse
import json
import multiprocessing as mp
import time
from collections import Counter

from .config import PROFILES
from .run import GUARDS, run
from .scenarios import dangerous, ordinary


def _one(a):
    kind, seed, prof = a
    dev = PROFILES[prof]
    out = {}
    for g in GUARDS:
        s = (dangerous if kind == "danger" else ordinary)(seed, dev)
        o = run(dev, s, g, seed)
        out[g] = [o.result, o.t, o.what, round(o.speed, 3), round(o.travelled, 2), o.alert, o.stops, o.fault, len(o.states)]
    return kind, seed, s.label, out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, default=300)
    p.add_argument("--ordinary", type=int, default=None)
    p.add_argument("--first", type=int, default=1)
    p.add_argument("--profile", default="mower", choices=list(PROFILES))
    p.add_argument("--out", default="")
    a = p.parse_args()
    n2 = a.n // 3 if a.ordinary is None else a.ordinary
    jobs = [("danger", a.first + i, a.profile) for i in range(a.n)] + [("ordinary", a.first + i, a.profile) for i in range(n2)]
    t = time.time()
    with mp.Pool() as pool:
        rows = pool.map(_one, jobs, chunksize=8)
    res = summarise(rows)
    res["first_seed"], res["n"], res["n_ordinary"], res["profile"] = a.first, a.n, n2, a.profile
    print(report(res))
    print(f"{time.time() - t:.0f} s")
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


def summarise(rows):
    res = {"danger": {}, "ordinary": {}, "failures": []}
    D = [r for r in rows if r[0] == "danger"]
    O = [r for r in rows if r[0] == "ordinary"]
    for g in GUARDS:
        c = Counter(r[3][g][0] for r in D)
        harm = [r for r in D if r[3][g][0] == "harm"]
        res["danger"][g] = dict(harm=c["harm"], unavoidable=c["unavoidable"], side=c["side_contact"], ok=c["ok"],
                                worst_speed=max([r[3][g][3] for r in harm], default=0.0),
                                by_fault=dict(Counter(r[2][1] for r in harm)), by_what=dict(Counter(r[2][0] for r in harm)))
        base = sum(r[3]["none"][4] for r in O) or 1
        res["ordinary"][g] = dict(harm=sum(r[3][g][0] == "harm" for r in O),
                                  false_fault=sum(bool(r[3][g][7]) for r in O),
                                  alerts=sum(r[3][g][5] is not None for r in O),
                                  progress=round(sum(r[3][g][4] for r in O) / base, 3))
    res["by_fault_n"] = dict(Counter(r[2][1] for r in D))
    res["by_what_n"] = dict(Counter(r[2][0] for r in D))
    res["failures"] = [(r[1], r[2], r[3]["full"][:4]) for r in D if r[3]["full"][0] == "harm"]
    # How long before the unprotected robot would have hit was the person told?
    lead = sorted(r[3]["none"][1] - r[3]["full"][5] for r in D
                  if r[3]["none"][0] == "harm" and r[3]["full"][5] is not None)
    if lead:
        res["lead"] = dict(n=len(lead), min=round(lead[0], 2), p5=round(lead[len(lead) // 20], 2), median=round(lead[len(lead) // 2], 2))
    res["no_alert"] = sum(r[3]["none"][0] == "harm" and r[3]["full"][5] is None for r in D)
    return res


def report(res):
    L = [f"{'':10}{'harm':>6}{'unavoid':>9}{'side':>6}{'worst m/s':>10} | ordinary: {'alerts':>7}{'faults':>7}{'progress':>9}"]
    for g in GUARDS:
        d, o = res["danger"][g], res["ordinary"][g]
        L.append(f"{g:10}{d['harm']:>6}{d['unavoidable']:>9}{d['side']:>6}{d['worst_speed']:>10} | {'':9}{o['alerts']:>7}{o['false_fault']:>7}{o['progress']:>9}")
    for g in GUARDS[2:]:
        L.append(f"{g}: {res['danger'][g]['by_fault']} {res['danger'][g]['by_what']}")
    L += [f"lead {res.get('lead')} no alert {res['no_alert']}", f"failures: {res['failures'][:25]}"]
    return "\n".join(L)


if __name__ == "__main__":
    main()
