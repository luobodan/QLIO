#!/usr/bin/env python3
"""ATE (RMSE, SE(3) Umeyama alignment) of a TUM trajectory against MCD pose_inW.csv, plus QLIO stats."""
import argparse
import sys

import numpy as np


def load_tum(path):
    rows = []
    with open(path) as f:
        for line in f:
            p = line.replace(',', ' ').split()
            if len(p) >= 8:
                try:
                    rows.append([float(v) for v in p[:8]])
                except ValueError:
                    continue
    return np.array(rows).reshape(-1, 8)


def load_mcd_gt(path):
    """pose_inW.csv: num, t, x, y, z, qx, qy, qz, qw (header line starts with a non-number)."""
    rows = []
    with open(path) as f:
        for line in f:
            p = line.replace(',', ' ').split()
            if len(p) < 9:
                continue
            try:
                vals = [float(v) for v in p[:9]]
            except ValueError:
                continue
            rows.append(vals[1:9])
    return np.array(rows).reshape(-1, 8)


def associate(t_est, t_gt, max_dt):
    idx = np.searchsorted(t_gt, t_est)
    pairs = []
    for i, j in enumerate(idx):
        best = None
        for k in (j - 1, j):
            if 0 <= k < len(t_gt):
                dt = abs(t_gt[k] - t_est[i])
                if dt <= max_dt and (best is None or dt < best[1]):
                    best = (k, dt)
        if best is not None:
            pairs.append((i, best[0]))
    return np.array(pairs, dtype=int).reshape(-1, 2)


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    u, _, vt = np.linalg.svd(cov)
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1
    r = u @ s @ vt
    return r, mu_d - r @ mu_s


def interpolated_ate(est, gt):
    """ATE RMSE with the ground-truth positions interpolated at the estimate's stamps (information only)."""
    keep = (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])
    if keep.sum() < 10:
        return float('nan')
    t, p = est[keep, 0], est[keep, 1:4]
    g = np.stack([np.interp(t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)], axis=1)
    r, tr = umeyama(p, g)
    return float(np.sqrt((((r @ p.T).T + tr - g) ** 2).sum(axis=1).mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--est', required=True)
    ap.add_argument('--gt')
    ap.add_argument('--label', default='run')
    ap.add_argument('--max', type=float, default=None)
    ap.add_argument('--max-dt', type=float, default=0.05)
    ap.add_argument('--res-nums')
    a = ap.parse_args()

    try:
        est = load_tum(a.est)
    except OSError:
        est = np.zeros((0, 8))
    if len(est) < 10:
        print(f'[ate] {a.label}: only {len(est)} poses written')
        return 1
    length = np.linalg.norm(np.diff(est[:, 1:4], axis=0), axis=1).sum()
    print(f'[ate] {a.label}: {len(est)} poses, {est[-1, 0] - est[0, 0]:.1f} s, path length {length:.1f} m')
    if a.res_nums:
        try:
            rn = np.loadtxt(a.res_nums, ndmin=2)
            # one row per filter iteration: avg time (us), bits per frame, original size, points used (0 when
            # resampling is off), residuals passed (0 without quantization), planes
            print(f'[ate] {a.label}: mean points/scan in estimation {rn[:, 3].mean():.1f}, '
                  f'mean bits/frame {rn[:, 1].mean():.0f}, mean residuals kept {rn[:, 4].mean():.1f}, '
                  f'mean planes {rn[:, 5].mean():.1f}')
        except (OSError, ValueError, IndexError):
            pass
    if not a.gt:
        return 0
    gt = load_mcd_gt(a.gt)
    gt = gt[np.argsort(gt[:, 0])]
    pairs = associate(est[:, 0], gt[:, 0], a.max_dt)
    if len(pairs) < 10:
        print(f'[ate] {a.label}: only {len(pairs)} poses matched the ground truth in time')
        return 1
    p_est, p_gt = est[pairs[:, 0], 1:4], gt[pairs[:, 1], 1:4]
    r, t = umeyama(p_est, p_gt)
    err = np.linalg.norm((r @ p_est.T).T + t - p_gt, axis=1)
    rmse = float(np.sqrt((err ** 2).mean()))
    verdict = ''
    ok = True
    if a.max is not None:
        ok = rmse <= a.max
        verdict = f' (criterion <= {a.max:.2f} m: {"PASS" if ok else "FAIL"})'
    print(f'[ate] {a.label}: matched {len(pairs)}/{len(est)} poses, ATE RMSE {rmse:.3f} m, '
          f'mean {err.mean():.3f} m, max {err.max():.3f} m{verdict}')
    # Both streams are 10 Hz but not synchronous: nearest-stamp matching adds up to 50 ms of motion to the error.
    print(f'[ate] {a.label}: ATE RMSE {interpolated_ate(est, gt):.3f} m with interpolated ground truth (information)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
