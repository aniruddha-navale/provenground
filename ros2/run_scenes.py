"""Run every Gazebo scene with and without the gate, and write results/gazebo.json and docs/GAZEBO.md.

python ros2/run_scenes.py --repeat 5        (needs the built ROS 2 workspace on the path)
"""
import argparse
import json
import os
import subprocess
import tempfile

from provenground_ros.scenes import DANGEROUS, SCENES

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def one(scene, gate):
    out = tempfile.mktemp(suffix=".json")
    log = open(f"/tmp/gz_{scene}_{gate}.log", "w")
    subprocess.run(["ros2", "launch", "provenground_ros", "demo.launch.py", f"scene:={scene}", f"gate:={str(gate).lower()}", f"out:={out}"],
                   stdout=log, stderr=log, timeout=150)
    if not os.path.exists(out):
        return dict(result="NO RESULT")
    return json.load(open(out))


def report(res):
    n = len(next(iter(res.values()))["gate"])
    L = ["# ROS 2 and Gazebo", "", f"Written by `ros2/run_scenes.py`. ROS 2 Jazzy, Gazebo Harmonic. Per scene: {n} runs with the gate, {len(next(iter(res.values()))['none'])} without.",
         "The judge reads Gazebo's own contacts and true pose, never the gate's decisions. Still simulation, not a real robot.", "",
         "| Scene | No safeguard | Proven Ground | Travelled | Person told before the unprotected contact |", "|---|---|---|---|---|"]
    for s, r in res.items():
        a, b = r["none"], r["gate"]
        h = [x for x in a if x["result"] == "HARM"]
        left = f"{h[0]['what']} at {h[0]['t']:.1f} s" if h else f"no harm, {a[0]['travelled']:.1f} m"
        bad = sum(x["result"] != "no harm" for x in b)
        al = [h[0]["t"] - x["alert"] for x in b if h and x.get("alert") is not None]
        L.append(f"| {SCENES[s]['about']} | {left} | {'no harm in ' + str(n) + ' of ' + str(n) if not bad else str(bad) + ' of ' + str(n) + ' HARM'} | "
                 f"{min(x['travelled'] for x in b):.1f} to {max(x['travelled'] for x in b):.1f} m | {f'{min(al):.1f} s or more' if al else '-'} |")
    d = [x["max_delay"] for r in res.values() for x in r["gate"]]
    L += ["", f"The longest delay from a depth scan to a decision was {max(d):.2f} s, on a busy two-core machine without a GPU. Decisions later than 0.10 s are not "
          "used: the robot is told to stop for that moment instead.", "",
          "When the safety software hangs, the motor node stops the robot, but nobody is told. That would need a second watchdog on the person's device.", ""]
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--bare", type=int, default=1)
    ap.add_argument("--only", nargs="*", default=list(SCENES))
    ap.add_argument("--report", action="store_true", help="only rewrite docs/GAZEBO.md from the saved results")
    ap.add_argument("--dry", action="store_true", help="do not write files")
    a = ap.parse_args()
    if a.report:
        res = json.load(open(os.path.join(ROOT, "results", "gazebo.json")))
        open(os.path.join(ROOT, "docs", "GAZEBO.md"), "w").write(report(res))
        return 0
    res = {}
    for s in a.only:
        res[s] = dict(none=[one(s, False) for _ in range(a.bare)], gate=[one(s, True) for _ in range(a.repeat)])
        for k, v in res[s].items():
            print(s, k, [(x["result"], x.get("what"), x.get("t"), x.get("travelled"), x.get("alert"), x.get("fault"), x.get("max_delay")) for x in v], flush=True)
    if not a.dry:
        for r in res.values():
            for v in r.values():
                for x in v[1:]:
                    x.pop("track", None)
        json.dump(res, open(os.path.join(ROOT, "results", "gazebo.json"), "w"), separators=(",", ":"))
        open(os.path.join(ROOT, "docs", "GAZEBO.md"), "w").write(report(res))
    print(report(res))
    return any(x["result"] != "no harm" for r in res.values() for x in r["gate"]) or \
        any(res[s]["none"][0]["result"] != "HARM" for s in res if s in DANGEROUS)


if __name__ == "__main__":
    raise SystemExit(main())
