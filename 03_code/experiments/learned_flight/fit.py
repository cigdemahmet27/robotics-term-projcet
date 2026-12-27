"""Same training as experiments/learned.py; saves the model and its threshold (2.5/h: half of 5/h, the other half is the stall channel)."""
import json, sys, numpy as np
sys.path.insert(0, "experiments")
from learned import read, FEATURES
from detect import conformal
root, cal, out = sys.argv[1:4]; F = len(FEATURES)
tr = read(root + "/s4_train") + read(root + "/s3_train")
X = np.vstack([x[y >= 0] for x, y, _ in tr]); y = np.concatenate([y[y >= 0] for _, y, _ in tr])
g = lambda M: np.log1p(np.abs(M[:, :F])); mu, sd = g(X).mean(0), g(X).std(0) + 1e-9
Z = np.column_stack([np.ones(len(X)), (g(X) - mu) / sd]); w = np.zeros(F + 1)
sw = np.where(y == 1, .5 / (y == 1).mean(), .5 / (y == 0).mean()); reg = np.r_[0, np.full(F, 1e-3)] * len(X)
for _ in range(50):
    p = 1 / (1 + np.exp(-np.clip(Z @ w, -30, 30)))
    w -= np.linalg.solve((Z * (sw * p * (1 - p))[:, None]).T @ Z + np.diag(reg + 1e-9), Z.T @ (sw * (p - y)) + reg * w)
c = np.vstack([x for d in (root + "/s3_cal", cal) for x, yy, _ in read(d) if not (yy != 0).any()])
s = np.column_stack([np.ones(len(c)), (g(c) - mu) / sd]) @ w
json.dump(dict(features=FEATURES, mu=mu.tolist(), sd=sd.tolist(), w=w.tolist(), threshold=conformal(s, 2.5), threshold_5=conformal(s, 5)), open(out, "w"), indent=1)
print("w", w.round(3), "threshold 2.5/h", conformal(s, 2.5), "5/h", conformal(s, 5))
