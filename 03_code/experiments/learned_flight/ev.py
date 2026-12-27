import sys, json, glob, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)) + "/run/03_code/experiments")
import detect as D, numpy as np
from concurrent.futures import ProcessPoolExecutor
from collision_detection.c1_learned import LearnedC1Detector
L = os.path.dirname(os.path.abspath(__file__)); TH = json.load(open(L + "/run/03_code/e_results/thresholds.json"))["thresholds"]
def one(p):
    r = D.one((p, TH)); imu, odom, cmd, con, start = D.load(p)
    det = LearnedC1Detector(L + "/model.json", stall_threshold=TH["5"]["stall"]); al = []
    for q, o, c in zip(imu, odom, cmd):
        det.world_speed = float(np.hypot(*o[8:10]))
        d = det.update(q[0], q[1:4], q[4:7], c[1:4], D.inverse_rotate_vector(o[8:11], o[4:8]))
        if d and q[0] > start: al.append((q[0], d.channel, np.array(D.rotate_vector(d.direction, o[4:8]))))
    ev = []
    for x in con:
        if x[0] < start: continue
        if ev and x[0] - ev[-1][1] <= .5: ev[-1][1] = x[0]
        else: ev.append([x[0], x[0], x])
    hits = []
    for t0, t1, x in ev:
        n, pos = x[4:7], odom[max(np.searchsorted(odom[:, 0], t0) - 1, 0), 1:4]
        n = x[1:4] - pos if np.linalg.norm(n) < .5 else (n if n @ (x[1:4] - pos) > 0 else -n)
        h = next((a for a in al if t0 - .02 <= a[0] <= t0 + 2), None)
        hits.append(None if h is None else dict(delay=float(h[0] - t0), channel=h[1], angle=D.angle(h[2], n / np.linalg.norm(n))))
    fa = [a for a in al if not any(e[0] - .02 <= a[0] <= e[1] + 2 for e in ev)]
    r["det"]["Learned@5"] = dict(hits=hits, false_impact=sum(a[1] == "impact" for a in fa), false_stall=sum(a[1] == "stall" for a in fa))
    return r
if __name__ == "__main__":
    ps = sorted(sum((glob.glob(d + "/*/telemetry.npz") for d in sys.argv[2:]), []))
    with ProcessPoolExecutor(8) as ex: R = list(ex.map(one, ps))
    json.dump(R, open(sys.argv[1], "w")); H = sum(r["hours"] for r in R); print(len(R), "flights", round(H, 2), "h")
    for n in R[0]["det"]:
        h = [x for r in R for x in r["det"][n]["hits"][:1]]; f = [(r["det"][n]["false_impact"], r["det"][n]["false_stall"]) for r in R]
        a = [x["angle"] for x in h if x]; dl = [x["delay"] for x in h if x]
        print(f"{n:10s} found {sum(x is not None and x['delay'] <= 1 for x in h)}/{len(h)} delay {np.median(dl)*1000 if dl else 0:.0f} ms angle {np.median(a) if a else 0:.1f}  false impact {sum(x for x,_ in f)} stall {sum(y for _,y in f)} = {sum(x+y for x,y in f)/H:.1f}/h")
