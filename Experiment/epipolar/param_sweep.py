#!/usr/bin/env python3
"""
Parameter sweep for epipolar constraint visualization.
Tests combinations of RANSAC threshold x frame gap x target timestamp.
"""
import sys
import os
sys.path.insert(0, os.path.dirname(__file__))

import cv2
import numpy as np
from gen_thesis_epipolar_fig import (
    load_associations, find_frame_pair, detect_and_track,
    symmetric_transfer_error, epipolar_probability,
    K, F_RANSAC_CONF
)

# ── Sweep parameters ──
RANSAC_THRESHOLDS = [0.5, 0.8, 1.0, 1.5, 2.0]
FRAME_GAPS = [3, 5, 7]
TARGET_TIMESTAMPS = [1341846313.789969, 1341846314.526085, 1341846315.261979]
SIGMA_EPI = 1.0

DATASET = "/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz"
ASSOC   = "/home/max/Dataset/TUM/associations/fr3_walking_xyz.txt"


def compute_F_with_threshold(pts_prev, pts_curr, ransac_thr):
    """Compute fundamental matrix with a specific RANSAC threshold."""
    F, inlier_mask = cv2.findFundamentalMat(
        pts_prev, pts_curr, cv2.FM_RANSAC, ransac_thr, F_RANSAC_CONF)
    if F is None or F.shape != (3, 3):
        return None, 0, None
    n_inliers = int(inlier_mask.sum()) if inlier_mask is not None else 0
    return F, n_inliers, inlier_mask.flatten().astype(bool)


def run_sweep():
    assocs = load_associations(ASSOC)
    print(f"Loaded {len(assocs)} association entries")
    print()

    results = []

    # Header
    hdr = (f"{'ts':>22s}  {'gap':>3s}  {'thr':>4s}  "
           f"{'nKP':>5s}  {'inlr':>5s}  {'ratio':>6s}  "
           f"{'med':>6s}  {'p95':>6s}  {'sigma':>6s}  "
           f"{'%dyn':>6s}")
    print(hdr)
    print("-" * len(hdr))

    for target_ts in TARGET_TIMESTAMPS:
        for gap in FRAME_GAPS:
            # Load images and track once per (ts, gap) pair
            idx_prev, idx_curr = find_frame_pair(assocs, target_ts, gap)
            _, rgb_prev_rel, _, _ = assocs[idx_prev]
            _, rgb_curr_rel, _, _ = assocs[idx_curr]

            img_prev = cv2.imread(os.path.join(DATASET, rgb_prev_rel))
            img_curr = cv2.imread(os.path.join(DATASET, rgb_curr_rel))
            if img_prev is None or img_curr is None:
                print(f"  SKIP ts={target_ts:.6f} gap={gap}: image not found")
                continue

            gray_prev = cv2.cvtColor(img_prev, cv2.COLOR_BGR2GRAY)
            gray_curr = cv2.cvtColor(img_curr, cv2.COLOR_BGR2GRAY)
            pts_prev, pts_curr = detect_and_track(gray_prev, gray_curr)
            n_kp = len(pts_prev)

            if n_kp < 20:
                print(f"  SKIP ts={target_ts:.6f} gap={gap}: only {n_kp} keypoints")
                continue

            for thr in RANSAC_THRESHOLDS:
                F, n_inliers, inlier_mask = compute_F_with_threshold(
                    pts_prev, pts_curr, thr)

                if F is None:
                    print(f"  FAIL ts={target_ts:.6f} gap={gap} thr={thr}")
                    continue

                inlier_ratio = n_inliers / n_kp

                d_sym, _, _ = symmetric_transfer_error(F, pts_prev, pts_curr)
                med = np.median(d_sym)
                p95 = np.percentile(d_sym, 95)

                # sigma_hat from inlier distances
                d_inlier = d_sym[inlier_mask]
                sigma_hat = np.sqrt(np.mean(d_inlier ** 2)) if len(d_inlier) > 0 else float('nan')

                p_epi = epipolar_probability(d_sym, sigma=SIGMA_EPI)
                pct_dyn = 100.0 * np.sum(p_epi > 0.5) / n_kp

                print(f"{target_ts:22.6f}  {gap:3d}  {thr:4.1f}  "
                      f"{n_kp:5d}  {n_inliers:5d}  {inlier_ratio:6.3f}  "
                      f"{med:6.3f}  {p95:6.2f}  {sigma_hat:6.3f}  "
                      f"{pct_dyn:5.1f}%")

                results.append({
                    'ts': target_ts, 'gap': gap, 'thr': thr,
                    'n_kp': n_kp, 'n_inliers': n_inliers,
                    'inlier_ratio': inlier_ratio,
                    'median': med, 'p95': p95,
                    'sigma_hat': sigma_hat, 'pct_dyn': pct_dyn,
                })

    # ── Summary: best combinations ──
    print()
    print("=" * 80)
    print("SUMMARY: Best parameter combinations")
    print("=" * 80)
    print()

    # Filter for reasonable dynamic detection rate (15-25%)
    good = [r for r in results if 15.0 <= r['pct_dyn'] <= 25.0]
    if not good:
        # Relax to 10-35%
        good = [r for r in results if 10.0 <= r['pct_dyn'] <= 35.0]
        print("(Relaxed dynamic range to 10-35% -- no results in 15-25%)")

    if good:
        # Sort by sigma_hat ascending (tightest static distribution)
        good.sort(key=lambda r: r['sigma_hat'])
        print(f"{'Rank':>4s}  {'ts':>22s}  {'gap':>3s}  {'thr':>4s}  "
              f"{'sigma':>6s}  {'%dyn':>6s}  {'inlr%':>6s}  {'med':>6s}  {'p95':>6s}")
        print("-" * 90)
        for i, r in enumerate(good[:10]):
            print(f"{i+1:4d}  {r['ts']:22.6f}  {r['gap']:3d}  {r['thr']:4.1f}  "
                  f"{r['sigma_hat']:6.3f}  {r['pct_dyn']:5.1f}%  "
                  f"{r['inlier_ratio']*100:5.1f}%  {r['median']:6.3f}  {r['p95']:6.2f}")
    else:
        print("No combinations found in target dynamic range.")
        print("All results sorted by sigma_hat:")
        results.sort(key=lambda r: r['sigma_hat'])
        for i, r in enumerate(results[:10]):
            print(f"{i+1:4d}  ts={r['ts']:.6f}  gap={r['gap']}  thr={r['thr']}  "
                  f"sigma={r['sigma_hat']:.3f}  %dyn={r['pct_dyn']:.1f}%  "
                  f"inlr={r['inlier_ratio']*100:.1f}%")

    print()
    print("Interpretation:")
    print("  - Lower sigma_hat = tighter static inlier distribution (cleaner F estimate)")
    print("  - %dyn in 15-25% = good separation for walking_xyz (1-2 people in scene)")
    print("  - Higher inlier ratio with low sigma_hat = robust F estimation")


if __name__ == '__main__':
    run_sweep()
