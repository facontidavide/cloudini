"""Experiment: how many bytes would a sensor-model predictor (Spindle's idea, made config-free) save on the
geometry of organized clouds, with Cloudini's own back end (zig-zag varint + ZSTD-1) and with an ideal context coder.

  python3 geom_model.py <DATA/v6_bench dir>
"""
import json
import sys
from pathlib import Path

import numpy as np
import zstandard

RES = 0.001
CHUNK = 32768
NP_TYPES = {2: "u1", 4: "<u2", 6: "<u4", 7: "<f4", 8: "<f8"}
ZC = zstandard.ZstdCompressor(level=1)


def load(d: Path):
    meta = json.loads((d / "meta.json").read_text())
    names, formats, offsets = [], [], []
    for f in meta["fields"]:
        names.append(f["name"]); formats.append(NP_TYPES[f["type"]]); offsets.append(f["offset"])
    dt = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": meta["point_step"]})
    fr = meta["frames"][0]
    a = np.fromfile(d / fr["file"], dtype=dt)
    return meta, a, fr["width"], fr["height"]


def zigzag1(r):
    """zig-zag + 1, as the V6 residual streams (0 is the NaN marker)."""
    r = r.astype(np.int64)
    return (((r << 1) ^ (r >> 63)) + 1).astype(np.uint64)


def varint_bytes(u):
    u = u.astype(np.uint64)
    out = []
    n = np.ones(len(u), dtype=np.int64)
    t = u >> np.uint64(7)
    while t.any():
        n += t != 0
        t >>= np.uint64(7)
    total = int(n.sum())
    buf = np.zeros(total, dtype=np.uint8)
    start = np.concatenate(([0], np.cumsum(n)[:-1]))
    for k in range(int(n.max())):
        sel = n > k
        b = ((u[sel] >> np.uint64(7 * k)) & np.uint64(0x7F)).astype(np.uint8)
        b |= ((n[sel] > k + 1).astype(np.uint8) << 7)
        buf[start[sel] + k] = b
    return buf.tobytes()


def vz(res):
    """Stage-1 bytes and ZSTD-1 bytes of a residual stream."""
    b = varint_bytes(zigzag1(res))
    return len(b), len(ZC.compress(b))


def ctx_entropy_bits(res):
    """Ideal bits of a static coder like spindle-fast: symbol (value < 16, else bit length + next bit) with the
    raw bits, in the context of the bit length of the previous residual (8 classes). Tables not counted."""
    u = zigzag1(res) - 1
    u = u.astype(np.uint64)
    nb = np.zeros(len(u), dtype=np.int64)
    t = u.copy()
    while t.any():
        nb += t != 0
        t >>= np.uint64(1)
    big = u >= 16
    sym = np.where(big, 16 + (nb - 5) * 2 + ((u >> np.maximum(nb - 2, 0).astype(np.uint64)) & np.uint64(1)).astype(np.int64),
                   u.astype(np.int64))
    raw = np.where(big, nb - 2, 0).sum()
    ctx = np.minimum(np.concatenate(([0], nb[:-1])), 7)
    bits = 0.0
    for c in range(8):
        s = sym[ctx == c]
        if len(s) == 0:
            continue
        cnt = np.bincount(s).astype(np.float64)
        cnt = cnt[cnt > 0]
        bits += -(cnt * np.log2(cnt / cnt.sum())).sum()
    return bits + raw


def ffill(q, valid):
    """Invalid points repeat the previous valid value (as the V6 predictors see them)."""
    idx = np.where(valid, np.arange(len(q)), 0)
    np.maximum.accumulate(idx, out=idx)
    out = q[idx]
    out[~valid & (idx == 0)] = 0
    return out


def predictors(v, K):
    """Residuals of one filled axis against the four V6 predictors."""
    n = len(v)
    prev = np.concatenate(([0], v[:-1]))
    lag = np.concatenate((np.zeros(K, np.int64), v[:-K])) if K < n else np.zeros(n, np.int64)
    ul = np.concatenate((np.zeros(K + 1, np.int64), v[:-K - 1])) if K + 1 < n else np.zeros(n, np.int64)
    med = np.median(np.stack([prev, lag, prev + lag - ul]), axis=0).astype(np.int64)
    prev2 = np.concatenate(([0, 0], v[:-2]))
    return {"prev": v - prev, "lagK": v - lag, "median": v - med, "second": v - (2 * prev - prev2)}


def best_stream(v, valid, K):
    """Per chunk, the predictor with the fewest stage-1 bytes (the V6 rule, on the whole chunk). Returns the
    residuals of the valid points."""
    P = predictors(v, K)
    out = []
    for s in range(0, len(v), CHUNK):
        sl = slice(s, min(s + CHUNK, len(v)))
        m = valid[sl]
        best = None
        for name, r in P.items():
            rr = r[sl][m]
            size = len(varint_bytes(zigzag1(rr)))
            if best is None or size < best[0]:
                best = (size, rr)
        out.append(best[1])
    return np.concatenate(out)


def report(label, streams, npts):
    s1 = zs = ent = 0
    for r in streams:
        a, b = vz(r)
        s1 += a; zs += b; ent += ctx_entropy_bits(r)
    print(f"    {label:<46} stage1 {8 * s1 / npts:6.2f}  zstd {8 * zs / npts:6.2f}  ideal-ctx {ent / npts:6.2f}   bits/valid point")
    return zs


def circ_mean(a, w, axis):
    return np.arctan2((np.sin(a) * w).sum(axis), (np.cos(a) * w).sum(axis))


def spin_model(x, y, z, valid, W, H, rng=None):
    """point(r, c) = Rz(A_c) (o_r + d v_r): a column azimuth per column, a line per row in the rotated frame.
    d is the range field (integer mm) when the cloud has one, else the projection on the line, quantized to RES.
    Returns the integer d, the prediction of q for every axis, and the number of bytes of the parameters."""
    X, Y, Z, V = (a.reshape(H, W).astype(np.float64) for a in (x, y, z, valid))
    hr = np.hypot(X, Y)
    wgt = V * (hr > 1.0)
    az = np.arctan2(Y, X)
    off = np.zeros((H, 1))
    for _ in range(3):
        A = circ_mean(az - off, wgt, 0)[None, :]
        off = circ_mean(az - A, wgt, 1)[:, None]
    O = np.zeros((H, 3)); D = np.zeros((H, 3))
    for it in range(4):
        c, s = np.cos(A), np.sin(A)
        Xp, Yp = X * c + Y * s, -X * s + Y * c           # Rz(-A) p
        Pp = np.stack([Xp, Yp, Z], -1)
        dq = np.zeros((H, W))
        for r in range(H):
            m = V[r] > 0
            if m.sum() < 8:
                continue
            p = Pp[r][m]
            if rng is not None:                            # p = O + range * D, least squares per axis
                t = rng.reshape(H, W)[r][m].astype(np.float64) * RES
                Am = np.stack([np.ones_like(t), t], 1)
                sol, *_ = np.linalg.lstsq(Am, p, rcond=None)
                O[r], D[r] = sol[0], sol[1]
            else:                                          # a line through the points (PCA), d along it
                mu = p.mean(0)
                _, _, vt = np.linalg.svd(p - mu, full_matrices=False)
                v = vt[0] * np.sign(vt[0] @ mu)
                O[r] = mu - (mu @ v) * v
                D[r] = v
        if rng is not None:
            T = rng.reshape(H, W).astype(np.float64) * RES
        else:
            T = np.rint(((Pp - O[:, None, :]) * D[:, None, :]).sum(-1) / RES) * RES
        Mp = O[:, None, :] + T[..., None] * D[:, None, :]   # the model in the rotated frame
        # The column azimuths again: the angle that turns the model onto the points.
        dA = np.arctan2(Y, X) - np.arctan2(Mp[..., 1], Mp[..., 0])
        A = circ_mean(dA, wgt * np.hypot(Mp[..., 0], Mp[..., 1]), 0)[None, :]
    c, s = np.cos(A), np.sin(A)
    Mx, My, Mz = Mp[..., 0] * c - Mp[..., 1] * s, Mp[..., 0] * s + Mp[..., 1] * c, Mp[..., 2]
    pred = [np.rint(m / RES).astype(np.int64).ravel() for m in (Mx, My, Mz)]
    d_int = np.rint(T / RES).astype(np.int64).ravel()
    params = len(ZC.compress(np.concatenate([A.ravel(), O.ravel(), D.ravel()]).astype(np.float32).tobytes()))
    return d_int, pred, params


def pinhole_model(x, y, z, valid, W, H):
    """x = a_c z + a0_c per column, y = b_r z + b0_r per row; z is the depth."""
    X, Y, Z, V = (a.reshape(H, W).astype(np.float64) for a in (x, y, z, valid))
    px = np.zeros((H, W)); py = np.zeros((H, W))
    Zq = np.rint(Z / RES) * RES
    par = []
    for c in range(W):
        m = V[:, c] > 0
        if m.sum() >= 4:
            k = np.polyfit(Zq[m, c], X[m, c], 1); px[:, c] = np.polyval(k, Zq[:, c]); par += list(k)
    for r in range(H):
        m = V[r] > 0
        if m.sum() >= 4:
            k = np.polyfit(Zq[r, m], Y[r, m], 1); py[r] = np.polyval(k, Zq[r]); par += list(k)
    pred = [np.rint(px / RES).astype(np.int64).ravel(), np.rint(py / RES).astype(np.int64).ravel()]
    return pred, len(ZC.compress(np.array(par, np.float32).tobytes()))


def main(root):
    for d in sorted(Path(root).iterdir()):
        if not (d / "meta.json").exists():
            continue
        meta, a, W, H = load(d)
        if H == 1:
            continue
        n = W * H
        x, y, z = a["x"], a["y"], a["z"]
        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        valid = finite & ((x != 0) | (y != 0) | (z != 0))
        nv = int(valid.sum())
        q = [np.where(valid, np.rint(np.where(finite, v, 0).astype(np.float64) / RES), 0).astype(np.int64) for v in (x, y, z)]
        print(f"{meta['name']}: {W}x{H}, {nv} valid of {n}, raw {a.nbytes} bytes")
        base = report("V6 today (best predictor per chunk, x y z)", [best_stream(ffill(v, valid), valid, W) for v in q], nv)
        has_range = "range" in a.dtype.names
        if d.name == "stereo":
            pred, pbytes = pinhole_model(x, y, z, valid, W, H)
            zs = best_stream(ffill(q[2], valid), valid, W)
            e = [(q[i] - pred[i])[valid] for i in range(2)]
            new = report("pinhole: z as today, x y from z", [zs] + e, nv) + pbytes
            print(f"    geometry {base} -> {new} bytes ({100 * new / base - 100:+.1f}%), parameters {pbytes} bytes")
            continue
        for use_range in ([False, True] if has_range else [False]):
            rng = a["range"] if use_range else None
            d_int, pred, pbytes = spin_model(x, y, z, valid, W, H, rng)
            e = [(q[i] - pred[i])[valid] for i in range(3)]
            hist = np.bincount(np.minimum(np.abs(np.concatenate(e)), 4), minlength=5) / (3 * nv)
            if use_range:
                new = report("spin model: x y z from the range field", e, nv) + pbytes
                rs = best_stream(ffill(d_int, valid), valid, W)
                rz = vz(rs)[1]
                print(f"    (the range field itself costs {8 * rz / nv:.2f} bits/valid point today, and stays)")
            else:
                ds = best_stream(ffill(d_int, valid), valid, W)
                new = report("spin model: d stream + x y z corrections", [ds] + e, nv) + pbytes
            print(f"    geometry {base} -> {new} bytes ({100 * new / base - 100:+.1f}%), parameters {pbytes} bytes; "
                  f"|e| = 0/1/2/3/4+: {' '.join(f'{100 * h:.1f}%' for h in hist)}")


if __name__ == "__main__":
    main(sys.argv[1])
