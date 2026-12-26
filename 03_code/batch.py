#!/usr/bin/env python3
"""Runs many headless episodes in parallel; finished ones are skipped, so it can be resumed.

Examples:
  # E4 (oracle detector, permanent vs C2):
  ./ros.sh python3 batch.py e4 --sets S1,S2 --split test --memory permanent,c2 --tau 240 --seeds 1,2,3 -j 4

  # E5 (full system: B1 = b1+permanent vs Ours = c1+c2 on S1,S2,S3 test):
  ./ros.sh python3 batch.py e5 --preset e5 --tau 240 --seeds 1,2,3 -j 3

  # S4 low-speed contact data collection for E2 (with telemetry.npz logging):
  ./ros.sh python3 batch.py s4_cal --sets S4 --split cal --detector oracle --memory permanent --seeds 1,2,3,4,5 --duration 35 --log-data -j 3

  # S3 false-alarm stress data collection for E1/E3 (with telemetry.npz logging):
  ./ros.sh python3 batch.py s3_cal --sets S3 --split cal --detector oracle --memory permanent --seeds 1 --duration 120 --log-data -j 3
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
ap.add_argument("--preset", default="", choices=["", "e5"],
                help="e5: paired B1 (b1+permanent) vs Ours (c1+c2) on S1,S2,S3 test")
ap.add_argument("--sets", default="S1,S2")
ap.add_argument("--split", default="cal", choices=["train", "cal", "test"])
ap.add_argument("--worlds", default="", help="comma list, instead of --sets/--split")
ap.add_argument("--detector", default="oracle", help="comma list: oracle,b1,c1")
ap.add_argument("--memory", default="permanent,c2")
ap.add_argument("--tau", default="240")
ap.add_argument("--v-max", type=float, default=1.0)
ap.add_argument("--v-safe", type=float, default=0.3)
ap.add_argument("--b1-threshold", type=float, default=None)
ap.add_argument("--response-gain", type=float, default=None)
ap.add_argument("--impact-threshold", type=float, default=None)
ap.add_argument("--stall-threshold", type=float, default=None)
ap.add_argument("--velocity-deficit-scale", type=float, default=None)
ap.add_argument("--tracking-growth-scale", type=float, default=None)
ap.add_argument("--seeds", default="1")
ap.add_argument("--duration", type=float, default=300.0)
ap.add_argument("--record", action="store_true")
ap.add_argument("--log-data", action="store_true", help="record telemetry.npz for offline E1-E3/E6")
ap.add_argument("-j", type=int, default=3)
a = ap.parse_args()

if a.preset == "e5":
    sets = "S1,S2,S3" if a.sets == "S1,S2" else a.sets
    split = "test"
    names = a.worlds.split(",") if a.worlds else [w for s in sets.split(",") for w in worlds(s, split)]
    pairs = [("b1", "permanent", None), ("c1", "c2", a.tau.split(",")[0])]
    jobs = [(w, det, mem, tau, seed) for seed, w in itertools.product(a.seeds.split(","), names) for det, mem, tau in pairs]
else:
    names = a.worlds.split(",") if a.worlds else [w for s in a.sets.split(",") for w in worlds(s, a.split)]
    jobs = []
    for seed, w, det, m in itertools.product(a.seeds.split(","), names, a.detector.split(","), a.memory.split(",")):
        for tau in (a.tau.split(",") if m == "c2" else [None]):
            jobs.append((w, det, m, tau, seed))

slots = Queue()
for i in range(a.j):
    slots.put(70 + i)


def job_dir(w, det, m, tau, seed):
    tag = f"{w}_{m}" if det == "oracle" else f"{w}_{det}_{m}"
    if tau:
        tag += f"_tau{tau}"
    return HERE / "results" / a.out / f"{tag}_s{seed}"


def run(job):
    w, det, m, tau, seed = job
    d = job_dir(w, det, m, tau, seed)
    if (d / "summary.json").exists():
        return job, "skipped"
    d.mkdir(parents=True, exist_ok=True)
    dom = slots.get()
    env = dict(os.environ, ROS_DOMAIN_ID=str(dom), GZ_PARTITION=f"bump_{dom}")
    patrol = "false" if w.startswith(("S3-", "S4-")) else "true"
    cmd = [
        str(HERE / "ros.sh"), "ros2", "launch", "bump_memory", "demo.launch.py",
        f"scenario:={w}", f"detector:={det}", f"memory:={m}",
        f"tau_invisible:={float(tau or 240)}", f"v_max:={a.v_max}", f"v_safe:={a.v_safe}",
        f"seed:={seed}", f"duration:={a.duration}", f"patrol:={patrol}",
        f"record:={str(a.record).lower()}", f"log_data:={str(a.log_data).lower()}",
        f"out:={d}",
    ]
    for name, value in (
        ("b1_threshold", a.b1_threshold),
        ("response_gain", a.response_gain),
        ("impact_threshold", a.impact_threshold),
        ("stall_threshold", a.stall_threshold),
        ("velocity_deficit_scale", a.velocity_deficit_scale),
        ("tracking_growth_scale", a.tracking_growth_scale),
    ):
        if value is not None:
            cmd.append(f"{name}:={value}")
    try:
        for _attempt in range(3):
            with open(d / "launch.log", "w") as log:
                p = subprocess.Popen(cmd, env=env, stdout=log, stderr=log, start_new_session=True)
                try:
                    p.wait(timeout=a.duration * 2.5 + 90)
                except subprocess.TimeoutExpired:
                    pass
                for sig in (signal.SIGINT, signal.SIGKILL):
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        break
                    time.sleep(2)
                p.wait()
            if (d / "summary.json").exists():
                s = json.loads((d / "summary.json").read_text())
                return job, (
                    f"ok goal={s['time_to_goal']} legs={s['legs']} hits={s['collisions']} "
                    f"rep={s['repeats']} wall={s['wall_hits']} blocked={s['blocked_time']} "
                    f"classes={s['classes']} crash={s['crashed']} rtf={s['rtf']}"
                )
        return job, "FAILED"
    finally:
        slots.put(dom)


bad = 0
with ThreadPoolExecutor(a.j) as ex:
    for n, (job, res) in enumerate(ex.map(run, jobs), 1):
        bad += res == "FAILED"
        print(f"[{n}/{len(jobs)}] {' '.join(str(x) for x in job)}: {res}", flush=True)
sys.exit(bad > 0)
