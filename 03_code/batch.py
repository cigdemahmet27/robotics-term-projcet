#!/usr/bin/env python3
"""Runs many headless episodes in parallel; finished ones are skipped, so it can be resumed.

  ./ros.sh python3 batch.py <out_dir> --sets S1,S2 --split cal --memory c2 --tau 30,60,120 --seeds 1 [-j 4]
Each episode: results/<out_dir>/<world>_<memory>[_tau<τ>]_s<seed>/summary.json
"""
import argparse
import itertools
import json
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "ros2_ws/src/bump_memory"))
from bump_memory.core.suite import worlds  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("out")
ap.add_argument("--sets", default="S1,S2")
ap.add_argument("--split", default="cal", choices=["train", "cal", "test"])
ap.add_argument("--worlds", default="", help="comma list, instead of --sets/--split")
ap.add_argument("--memory", default="permanent,c2")
ap.add_argument("--tau", default="600")
ap.add_argument("--seeds", default="1")
ap.add_argument("--duration", type=float, default=300.0)
ap.add_argument("--record", action="store_true")
ap.add_argument("-j", type=int, default=4)
a = ap.parse_args()

names = a.worlds.split(",") if a.worlds else [w for s in a.sets.split(",") for w in worlds(s, a.split)]
jobs = []
for seed, w, m in itertools.product(a.seeds.split(","), names, a.memory.split(",")):
    for tau in (a.tau.split(",") if m == "c2" else [None]):
        jobs.append((w, m, tau, seed))
slots = Queue()
for i in range(a.j):
    slots.put(70 + i)


def run(job):
    w, m, tau, seed = job
    d = HERE / "results" / a.out / (f"{w}_{m}" + (f"_tau{tau}" if tau else "") + f"_s{seed}")
    if (d / "summary.json").exists():
        return job, "skipped"
    d.mkdir(parents=True, exist_ok=True)
    dom = slots.get()
    env = dict(os.environ, ROS_DOMAIN_ID=str(dom), GZ_PARTITION=f"bump_{dom}")
    cmd = [str(HERE / "ros.sh"), "ros2", "launch", "bump_memory", "demo.launch.py", f"scenario:={w}", f"memory:={m}",
           f"tau_invisible:={float(tau or 600)}", f"seed:={seed}", f"duration:={a.duration}", "patrol:=true",
           f"record:={str(a.record).lower()}", f"out:={d}"]
    try:
        for attempt in range(3):
            with open(d / "launch.log", "w") as log:
                p = subprocess.Popen(cmd, env=env, stdout=log, stderr=log, start_new_session=True)
                try:
                    p.wait(timeout=a.duration * 2.5 + 90)
                except subprocess.TimeoutExpired:
                    pass
                for sig in (signal.SIGINT, signal.SIGKILL):       # only this episode's own processes
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        break
                    time.sleep(2)
                p.wait()
            if (d / "summary.json").exists():
                s = json.loads((d / "summary.json").read_text())
                return job, f"ok goal={s['time_to_goal']} legs={s['legs']} hits={s['collisions']} rep={s['repeats']} wall={s['wall_hits']} " \
                            f"blocked={s['blocked_time']} classes={s['classes']} crash={s['crashed']} rtf={s['rtf']}"
        return job, "FAILED"
    finally:
        slots.put(dom)


bad = 0
with ThreadPoolExecutor(a.j) as ex:
    for n, (job, res) in enumerate(ex.map(run, jobs), 1):
        bad += res == "FAILED"
        print(f"[{n}/{len(jobs)}] {' '.join(str(x) for x in job)}: {res}", flush=True)
sys.exit(bad > 0)
