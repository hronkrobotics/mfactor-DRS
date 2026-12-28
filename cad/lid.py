"""Sample the 86/FR-S trunk lid where the swan-neck feet sit (from the car model in the SCION FRS project) -> lid.json."""
import json
from pathlib import Path
import numpy as np
H = Path(__file__).parent
S, Y = np.arange(3850, 4071, 10.0), np.arange(220, 381, 10.0)


def height(v, t, s, y):
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]; px, py = -s, y
    d = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    with np.errstate(divide="ignore", invalid="ignore"):
        l1 = ((b[:, 1] - c[:, 1]) * (px - c[:, 0]) + (c[:, 0] - b[:, 0]) * (py - c[:, 1])) / d
        l2 = ((c[:, 1] - a[:, 1]) * (px - c[:, 0]) + (a[:, 0] - c[:, 0]) * (py - c[:, 1])) / d
    l3 = 1 - l1 - l2; ok = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
    return (l1 * a[:, 2] + l2 * b[:, 2] + l3 * c[:, 2])[ok].max() if ok.any() else np.nan


if __name__ == "__main__":
    z = np.load(H / "cache/car.npz"); k = [f for f in z.files if "Trunk" in f and f.endswith("|v")][0]; v, t = z[k], z[k[:-1] + "t"]
    v = v[:]; L = np.array([[height(v, t, s, y) for y in Y] for s in S]); R = np.array([[height(v, t, s, -y) for y in Y] for s in S])
    print("missing", np.isnan(L).sum(), np.isnan(R).sum(), "left/right difference max %.2f mm" % np.nanmax(abs(L - R)))
    Z = np.nanmean([L, R], axis=0); json.dump(dict(s=S.tolist(), y=Y.tolist(), z=Z.round(2).tolist()), open(H / "lid.json", "w"))
    for i in range(0, len(S), 4): print(int(S[i]), Z[i, ::4].round(1))
