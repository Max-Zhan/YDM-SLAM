#!/usr/bin/env python3
"""
Generate thesis Figure: Epipolar Constraint Dynamic Probability (§2.2.3)
  (a) 前一帧 I_{t-1} ORB特征点
  (b) 当前帧 I_t 极线可视化
  (c) 极线偏离距离 d_sym (colored keypoints)
  (d) 对称转移误差分布 histogram
  (e) 对极动态概率 p_epi

Usage:
  python Experiment/epipolar/gen_thesis_epipolar_fig.py
"""

import argparse
import cv2
import numpy as np
import os
from scipy.spatial.transform import Rotation

# ── TUM fr3 camera intrinsics ──
FX, FY, CX, CY = 535.4, 539.2, 320.1, 247.6
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], dtype=np.float64)

# ── Epipolar parameters (matching DynamicProbEstimator) ──
SIGMA_EPI = 1.0       # Gaussian width for distance → probability
F_RANSAC_THR = 0.5    # RANSAC threshold (px)
F_RANSAC_CONF = 0.99

# ── ORB parameters ──
ORB_NFEATURES = 4000

# ═══════════════════════════════════════════════════════════════
# TUM data helpers (shared with flow_residual script)
# ═══════════════════════════════════════════════════════════════
def load_groundtruth(gt_path):
    poses = {}
    with open(gt_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            ts = float(parts[0])
            poses[ts] = [float(x) for x in parts[1:]]
    return poses

def find_closest_pose(poses, timestamp, max_diff=0.05):
    best_ts, best_diff = None, float('inf')
    for ts in poses:
        diff = abs(ts - timestamp)
        if diff < best_diff:
            best_diff = diff
            best_ts = ts
    if best_diff > max_diff:
        return None
    return poses[best_ts]

def pose_to_matrix(pose):
    tx, ty, tz, qx, qy, qz, qw = pose
    R = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [tx, ty, tz]
    return T

def load_associations(assoc_path):
    entries = []
    with open(assoc_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            entries.append((float(parts[0]), parts[1], float(parts[2]), parts[3]))
    return entries

def find_frame_pair(associations, target_ts, frame_gap=5):
    best_idx, best_diff = 0, float('inf')
    for i, (ts, _, _, _) in enumerate(associations):
        diff = abs(ts - target_ts)
        if diff < best_diff:
            best_diff = diff
            best_idx = i
    idx_curr = best_idx
    idx_prev = max(0, best_idx - frame_gap)
    return idx_prev, idx_curr

# ═══════════════════════════════════════════════════════════════
# Fundamental matrix from ground-truth pose
# ═══════════════════════════════════════════════════════════════
def compute_fundamental_from_pose(Tcw_prev, Tcw_curr):
    """F = K^{-T} [t]_x R K^{-1}, where R,t = relative pose prev→curr."""
    T_rel = Tcw_curr @ np.linalg.inv(Tcw_prev)
    R = T_rel[:3, :3]
    t = T_rel[:3, 3]
    tx = np.array([[0, -t[2], t[1]],
                   [t[2], 0, -t[0]],
                   [-t[1], t[0], 0]], dtype=np.float64)
    E = tx @ R
    K_inv = np.linalg.inv(K)
    F = K_inv.T @ E @ K_inv
    # Normalize so that ||F||_fro = 1
    F = F / (np.linalg.norm(F) + 1e-12)
    return F

def compute_fundamental_ransac(pts_prev, pts_curr):
    """Compute F via RANSAC from point correspondences (matches C++ code)."""
    F, inlier_mask = cv2.findFundamentalMat(
        pts_prev, pts_curr, cv2.FM_RANSAC, F_RANSAC_THR, F_RANSAC_CONF)
    if F is None or F.shape != (3, 3):
        return None, None, None
    n_inliers = int(inlier_mask.sum()) if inlier_mask is not None else 0
    return F, n_inliers, inlier_mask.flatten().astype(bool)

# ═══════════════════════════════════════════════════════════════
# Keypoint detection + LK tracking
# ═══════════════════════════════════════════════════════════════
def detect_and_track(img_prev_gray, img_curr_gray, nfeatures=ORB_NFEATURES):
    """Detect ORB in prev, track to curr via LK optical flow with forward-backward check."""
    orb = cv2.ORB_create(nfeatures=nfeatures)
    kps = orb.detect(img_prev_gray, None)
    pts_prev = np.array([kp.pt for kp in kps], dtype=np.float32).reshape(-1, 1, 2)

    lk_params = dict(winSize=(21, 21), maxLevel=3,
                     criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

    # Forward: prev → curr
    pts_curr, st_fwd, _ = cv2.calcOpticalFlowPyrLK(
        img_prev_gray, img_curr_gray, pts_prev, None, **lk_params)
    # Backward: curr → prev (consistency check)
    pts_back, st_bwd, _ = cv2.calcOpticalFlowPyrLK(
        img_curr_gray, img_prev_gray, pts_curr, None, **lk_params)

    st_fwd = st_fwd.flatten().astype(bool)
    st_bwd = st_bwd.flatten().astype(bool)
    # Forward-backward error
    fb_err = np.linalg.norm((pts_prev - pts_back).reshape(-1, 2), axis=1)

    # Texture quality filter: reject low-texture keypoints
    eig = cv2.cornerMinEigenVal(img_prev_gray, blockSize=7)
    eig_at_pts = np.array([eig[int(y), int(x)]
                           for x, y in pts_prev.reshape(-1, 2)])
    eig_thr = np.percentile(eig_at_pts[st_fwd], 15)  # reject bottom 15%

    good = st_fwd & st_bwd & (fb_err < 1.0) & (eig_at_pts >= eig_thr)

    pts_prev_good = pts_prev[good].reshape(-1, 2)
    pts_curr_good = pts_curr[good].reshape(-1, 2)
    return pts_prev_good, pts_curr_good

# ═══════════════════════════════════════════════════════════════
# Symmetric transfer error + probability
# ═══════════════════════════════════════════════════════════════
def symmetric_transfer_error(F, pts_prev, pts_curr):
    """d_sym = d(p_curr, F*p_prev) + d(p_prev, F^T*p_curr)"""
    ones = np.ones((len(pts_prev), 1), dtype=np.float64)
    hp = np.hstack([pts_prev, ones])   # (N, 3)
    hc = np.hstack([pts_curr, ones])

    # Forward: epilines in curr image from prev points
    l_curr = (F @ hp.T).T             # (N, 3)
    num_fwd = np.abs(np.sum(hc * l_curr, axis=1))
    den_fwd = np.sqrt(l_curr[:, 0]**2 + l_curr[:, 1]**2) + 1e-9
    d_fwd = num_fwd / den_fwd

    # Backward: epilines in prev image from curr points
    l_prev = (F.T @ hc.T).T
    num_bwd = np.abs(np.sum(hp * l_prev, axis=1))
    den_bwd = np.sqrt(l_prev[:, 0]**2 + l_prev[:, 1]**2) + 1e-9
    d_bwd = num_bwd / den_bwd

    return d_fwd + d_bwd, d_fwd, l_curr

def epipolar_probability(d, sigma=SIGMA_EPI):
    """p_epi = 1 - exp(-d^2 / (2*sigma^2))"""
    return np.clip(1.0 - np.exp(-d**2 / (2.0 * sigma**2)), 1e-6, 1.0 - 1e-6)

# ═══════════════════════════════════════════════════════════════
# Figure generation (2×3 layout)
# ═══════════════════════════════════════════════════════════════
def make_figure(img_prev_bgr, img_curr_bgr, pts_prev, pts_curr,
                F, d_sym, d_fwd, l_curr, p_epi, inlier_mask, output_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    import matplotlib.colors as mcolors

    zh_font = None
    for fname in ['/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
                  '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
                  '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                  '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf']:
        if os.path.isfile(fname):
            zh_font = FontProperties(fname=fname, size=11)
            break
    if zh_font is None:
        zh_font = FontProperties(size=11)
    zh_sm = zh_font.copy()
    zh_sm.set_size(9)

    prev_rgb = cv2.cvtColor(img_prev_bgr, cv2.COLOR_BGR2RGB)
    curr_rgb = cv2.cvtColor(img_curr_bgr, cv2.COLOR_BGR2RGB)
    h, w = img_curr_bgr.shape[:2]

    fig, axes = plt.subplots(2, 3, figsize=(18, 10), dpi=150,
                             constrained_layout=True)
    for ax in axes.flat:
        ax.axis('off')

    # ── (a) 前一帧特征点 ──
    axes[0, 0].imshow(prev_rgb, aspect='auto')
    axes[0, 0].scatter(pts_prev[:, 0], pts_prev[:, 1],
                       s=10, c='lime', edgecolors='k', linewidths=0.3, alpha=0.8)
    axes[0, 0].set_title('(a) \u524d\u4e00\u5e27 $I_{t-1}$ \u7279\u5f81\u70b9',
                         fontproperties=zh_font)

    # ── (b) 当前帧极线可视化 (subset of epilines) ──
    axes[0, 1].imshow(curr_rgb, aspect='auto')
    # Draw ~40 epilines: pick evenly spaced indices mixing high/low distance
    order = np.argsort(d_sym)
    n_lines = min(40, len(d_sym))
    idx_show = order[np.linspace(0, len(order) - 1, n_lines, dtype=int)]
    cmap = plt.cm.coolwarm
    d_max_vis = np.percentile(d_sym, 95)
    for i in idx_show:
        a_l, b_l, c_l = l_curr[i]
        # Epiline: a*x + b*y + c = 0 → y = -(a*x + c) / b
        x0, x1 = 0, w - 1
        if abs(b_l) > 1e-9:
            y0 = -(a_l * x0 + c_l) / b_l
            y1 = -(a_l * x1 + c_l) / b_l
        else:
            continue
        color = cmap(min(d_sym[i] / max(d_max_vis, 1e-6), 1.0))
        axes[0, 1].plot([x0, x1], [y0, y1], color=color, lw=1.0, alpha=0.7)
    axes[0, 1].scatter(pts_curr[:, 0], pts_curr[:, 1], s=14,
                       c=np.clip(d_sym / max(d_max_vis, 1e-6), 0, 1),
                       cmap='coolwarm', edgecolors='k', linewidths=0.3, alpha=0.9)
    axes[0, 1].set_xlim(0, w)
    axes[0, 1].set_ylim(h, 0)
    axes[0, 1].set_title('(b) \u5f53\u524d\u5e27\u6781\u7ebf\u53ef\u89c6\u5316',
                         fontproperties=zh_font)

    # ── (c) 极线偏离距离 d_sym (all keypoints colored) ──
    axes[0, 2].imshow(curr_rgb, aspect='auto')
    sc = axes[0, 2].scatter(pts_curr[:, 0], pts_curr[:, 1], s=12,
                            c=d_sym, cmap='hot', vmin=0, vmax=d_max_vis,
                            edgecolors='k', linewidths=0.3, alpha=0.9)
    fig.colorbar(sc, ax=axes[0, 2], fraction=0.046, pad=0.04, label='pixels')
    axes[0, 2].set_title('(c) \u5bf9\u79f0\u8f6c\u79fb\u8bef\u5dee $d_{sym}$',
                         fontproperties=zh_font)

    # ── (d) 对称转移误差分布 + theoretical curve ──
    axes[1, 0].axis('on')
    d_inlier = d_sym[inlier_mask] if inlier_mask is not None else d_sym
    d_outlier = d_sym[~inlier_mask] if inlier_mask is not None else np.array([])
    x_max = np.percentile(d_sym, 98) * 1.3
    bins = np.linspace(0, x_max, 80)
    # Stacked histogram: inliers (static) + outliers (dynamic)
    if len(d_outlier) > 0:
        axes[1, 0].hist([d_inlier, d_outlier], bins=bins, color=['steelblue', 'salmon'],
                        alpha=0.7, density=True, stacked=True,
                        label=['static (inlier)', 'dynamic (outlier)'])
    else:
        axes[1, 0].hist(d_inlier, bins=bins, color='steelblue', alpha=0.7, density=True,
                        label='$d_{sym}$')
    # Fit half-normal to inliers: sigma_fit = sqrt(mean(d^2))
    sigma_fit = np.sqrt(np.mean(d_inlier**2))
    x_curve = np.linspace(0, x_max, 300)
    # Half-normal PDF: f(d) = (2/(sigma*sqrt(2*pi))) * exp(-d^2/(2*sigma^2))
    pdf_hn = (2.0 / (sigma_fit * np.sqrt(2 * np.pi))) * np.exp(-x_curve**2 / (2 * sigma_fit**2))
    axes[1, 0].plot(x_curve, pdf_hn, 'k--', lw=1.5,
                    label='$\\mathcal{N}(0,\\hat{\\sigma}^2)$, $\\hat{\\sigma}$=%.2f px' % sigma_fit)
    # Overlay probability curve on twin axis
    p_curve = 1.0 - np.exp(-x_curve**2 / (2.0 * SIGMA_EPI**2))
    ax_twin = axes[1, 0].twinx()
    ax_twin.plot(x_curve, p_curve, 'r-', lw=2,
                 label='$p_{epi}=1-e^{-d^2/2\\sigma^2}$')
    ax_twin.set_ylabel('$p_{epi}$', fontsize=9)
    ax_twin.set_ylim(0, 1.05)
    ax_twin.legend(fontsize=7, loc='right')
    axes[1, 0].axvline(SIGMA_EPI, color='orange', ls='--', lw=1.5,
                       label='$\\sigma_{epi}$=%.1f px' % SIGMA_EPI)
    axes[1, 0].legend(fontsize=7, loc='upper right')
    axes[1, 0].set_xlabel('$d_{sym}$ (pixels)', fontsize=9)
    axes[1, 0].set_ylabel('density', fontsize=9)
    axes[1, 0].set_title('(d) \u5bf9\u79f0\u8f6c\u79fb\u8bef\u5dee\u5206\u5e03',
                         fontproperties=zh_font)

    # ── (e) 对极动态概率 p_epi ──
    axes[1, 1].imshow(curr_rgb, aspect='auto')
    # Scale point size by probability: dynamic points are larger
    sizes = 6 + 30 * p_epi  # 6 for static, up to 36 for dynamic
    sc2 = axes[1, 1].scatter(pts_curr[:, 0], pts_curr[:, 1], s=sizes,
                             c=p_epi, cmap='jet', vmin=0, vmax=1.0,
                             edgecolors='k', linewidths=0.3, alpha=0.9)
    fig.colorbar(sc2, ax=axes[1, 1], fraction=0.046, pad=0.04, label='$p_{epi}$')
    axes[1, 1].set_title('(e) \u5bf9\u6781\u52a8\u6001\u6982\u7387 $p_{epi}$',
                         fontproperties=zh_font)

    # ── (f) empty ──
    axes[1, 2].axis('off')

    plt.savefig(output_path, bbox_inches='tight', pad_inches=0.1)
    plt.close()
    print('Saved figure to:', output_path)

    # Save individual images
    base = os.path.splitext(output_path)[0]
    cv2.imwrite(base + '_a_prev.png', img_prev_bgr)
    cv2.imwrite(base + '_b_curr.png', img_curr_bgr)
    print('Saved individual images:', base + '_*.png')

# ═══════════════════════════════════════════════════════════════
# Main
# ═══════════════════════════════════════════════════════════════
def main():
    parser = argparse.ArgumentParser(description='Generate thesis epipolar figure')
    parser.add_argument('--dataset', type=str,
                        default='/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz',
                        help='TUM dataset directory')
    parser.add_argument('--assoc', type=str,
                        default='/home/max/Dataset/TUM/associations/fr3_walking_xyz.txt',
                        help='Associations file')
    parser.add_argument('--target-ts', type=float, default=1341846313.789969,
                        help='Target RGB timestamp')
    parser.add_argument('--frame-gap', type=int, default=2,
                        help='Frame gap between prev and curr')
    parser.add_argument('--method', type=str, default='ransac',
                        choices=['pose', 'ransac'],
                        help='F computation method: pose (GT) or ransac')
    parser.add_argument('--sigma', type=float, default=SIGMA_EPI,
                        help='Gaussian sigma for epipolar probability')
    parser.add_argument('--output', type=str,
                        default='Experiment/epipolar/output/thesis_fig_epipolar.png',
                        help='Output figure path')
    args = parser.parse_args()

    assocs = load_associations(args.assoc)
    idx_prev, idx_curr = find_frame_pair(assocs, args.target_ts, args.frame_gap)
    ts_prev, rgb_prev_rel, _, _ = assocs[idx_prev]
    ts_curr, rgb_curr_rel, _, _ = assocs[idx_curr]
    print(f'Frame prev: ts={ts_prev:.6f} {rgb_prev_rel}')
    print(f'Frame curr: ts={ts_curr:.6f} {rgb_curr_rel}')

    img_prev = cv2.imread(os.path.join(args.dataset, rgb_prev_rel))
    img_curr = cv2.imread(os.path.join(args.dataset, rgb_curr_rel))

    # Detect ORB + LK track
    gray_prev = cv2.cvtColor(img_prev, cv2.COLOR_BGR2GRAY)
    gray_curr = cv2.cvtColor(img_curr, cv2.COLOR_BGR2GRAY)
    pts_prev, pts_curr = detect_and_track(gray_prev, gray_curr)
    print(f'Tracked keypoints: {len(pts_prev)}')

    # Compute fundamental matrix
    inlier_mask = None
    if args.method == 'ransac':
        F, n_inliers, inlier_mask = compute_fundamental_ransac(pts_prev, pts_curr)
        if F is None:
            print('ERROR: RANSAC failed to compute F')
            return
        print(f'Fundamental matrix (RANSAC, {n_inliers} inliers):\n{F}')
    else:
        gt_path = os.path.join(args.dataset, 'groundtruth.txt')
        poses = load_groundtruth(gt_path)
        pose_prev = find_closest_pose(poses, ts_prev)
        pose_curr = find_closest_pose(poses, ts_curr)
        if pose_prev is None or pose_curr is None:
            print('ERROR: Cannot find ground truth poses')
            return
        Twc_prev = pose_to_matrix(pose_prev)
        Twc_curr = pose_to_matrix(pose_curr)
        Tcw_prev = np.linalg.inv(Twc_prev)
        Tcw_curr = np.linalg.inv(Twc_curr)
        F = compute_fundamental_from_pose(Tcw_prev, Tcw_curr)
        print(f'Fundamental matrix (from GT pose):\n{F}')

    # Symmetric transfer error
    d_sym, d_fwd, l_curr = symmetric_transfer_error(F, pts_prev, pts_curr)
    print(f'd_sym range: [{d_sym.min():.3f}, {d_sym.max():.3f}]')
    print(f'd_sym median: {np.median(d_sym):.3f}, 95th: {np.percentile(d_sym, 95):.3f}')

    # Epipolar probability
    p_epi = epipolar_probability(d_sym, sigma=args.sigma)
    n_dyn = np.sum(p_epi > 0.5)
    print(f'p_epi > 0.5: {n_dyn}/{len(p_epi)} ({100*n_dyn/len(p_epi):.1f}%)')

    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    make_figure(img_prev, img_curr, pts_prev, pts_curr,
                F, d_sym, d_fwd, l_curr, p_epi, inlier_mask, args.output)


if __name__ == '__main__':
    main()
