"""(1) the spin model with integer-only prediction (what a decoder would run); (2) what the other fields cost."""
import sys
from pathlib import Path
import numpy as np
from geom_model import *

def spin_fit(x, y, z, valid, W, H):
    X, Y, Z, V = (a.reshape(H, W).astype(np.float64) for a in (x, y, z, valid))
    wgt = V * (np.hypot(X, Y) > 1.0)
    az = np.arctan2(Y, X); off = np.zeros((H, 1))
    for _ in range(3):
        A = circ_mean(az - off, wgt, 0)[None, :]; off = circ_mean(az - A, wgt, 1)[:, None]
    O = np.zeros((H, 3)); D = np.zeros((H, 3)); D[:, 0] = 1
    for it in range(4):
        c, s = np.cos(A), np.sin(A)
        Pp = np.stack([X * c + Y * s, -X * s + Y * c, Z], -1)
        for r in range(H):
            m = V[r] > 0
            if m.sum() < 8: continue
            p = Pp[r][m]; mu = p.mean(0)
            _, _, vt = np.linalg.svd(p - mu, full_matrices=False)
            v = vt[0] * np.sign(vt[0] @ mu); O[r] = mu - (mu @ v) * v; D[r] = v
        T = np.rint(((Pp - O[:, None, :]) * D[:, None, :]).sum(-1) / RES) * RES
        Mp = O[:, None, :] + T[..., None] * D[:, None, :]
        A = circ_mean(np.arctan2(Y, X) - np.arctan2(Mp[..., 1], Mp[..., 0]), wgt * np.hypot(Mp[..., 0], Mp[..., 1]), 0)[None, :]
    return A.ravel(), O, D

def int_predict(d, Oi, Di, ci, si, H, W):
    """d: int64 (H, W). Oi: int64 (H,3) in units of RES * 2^-12. Di: (H,3) scaled 2^30. ci, si: (W,) scaled 2^24."""
    M = Oi[:, None, :] + ((d[..., None] * Di[:, None, :]) >> 18)
    half = 1 << 35
    x = (M[..., 0] * ci[None, :] - M[..., 1] * si[None, :] + half) >> 36
    y = (M[..., 0] * si[None, :] + M[..., 1] * ci[None, :] + half) >> 36
    zz = (M[..., 2] + (1 << 11)) >> 12
    return x, y, zz

for d in sorted(Path(sys.argv[1]).iterdir()):
    if not d.name.startswith("ouster"): continue
    meta, a, W, H = load(d)
    x, y, z = a["x"], a["y"], a["z"]
    valid = (x != 0) | (y != 0) | (z != 0); nv = int(valid.sum())
    q = [np.rint(v.astype(np.float64) / RES).astype(np.int64) for v in (x, y, z)]
    A, O, D = spin_fit(x, y, z, valid, W, H)
    Oi = np.rint(O / RES * 4096).astype(np.int64); Di = np.rint(D * 2**30).astype(np.int64)
    ci = np.rint(np.cos(A) * 2**24).astype(np.int64); si = np.rint(np.sin(A) * 2**24).astype(np.int64)
    # the encoder: d from the float projection with the integer parameters, then the integer prediction
    c, s = ci / 2**24, si / 2**24
    X, Y, Z = (v.reshape(H, W).astype(np.float64) / RES for v in (x, y, z))
    Pp = np.stack([X * c + Y * s, -X * s + Y * c, Z], -1) - Oi[:, None, :] / 4096
    Df = Di / 2**30
    dq = np.rint((Pp * Df[:, None, :]).sum(-1) / (Df * Df).sum(-1)[:, None]).astype(np.int64)
    px, py, pz = int_predict(dq, Oi, Di, ci, si, H, W)
    e = [(q[i] - p.ravel())[valid] for i, p in enumerate((px, py, pz))]
    ds = best_stream(ffill(dq.ravel(), valid), valid, W)
    base = sum(vz(best_stream(ffill(v, valid), valid, W))[1] for v in q)
    par = np.concatenate([np.diff(ci, prepend=0), np.diff(si, prepend=0), Oi.ravel(), Di.ravel()])
    pbytes = len(ZC.compress(varint_bytes(zigzag1(par))))
    new = sum(vz(r)[1] for r in [ds] + e) + pbytes
    emax = max(int(np.abs(r).max()) for r in e)
    print(f"{meta['name']:16} geometry {base:7d} -> {new:7d} ({100*new/base-100:+.1f}%) params {pbytes}  max|e| {emax}  d {8*vz(ds)[1]/nv:.2f} b  e {8*sum(vz(r)[1] for r in e)/nv:.2f} b")
    # the other fields: delta from the previous point (V5 integer sections, roughly) against the best of the four V6 predictors
    out = []
    for name in a.dtype.names[3:]:
        v = a[name]
        if v.dtype.kind == "f": v = np.rint(v.astype(np.float64))      # refined resolution: 1 for integer-valued floats
        v = v.astype(np.int64)
        allp = np.ones(len(v), bool)
        dl = vz(np.diff(v, prepend=0))[1]
        b4 = vz(best_stream(v, allp, W))[1]
        b4v = vz(best_stream(ffill(v, valid), valid, W))[1]
        out.append(f"{name} {dl}/{b4}/{b4v}")
    print("    other fields, zstd bytes (delta / best of 4 / best of 4 on valid points only): " + "  ".join(out) + f"   raw total {a.nbytes}")
