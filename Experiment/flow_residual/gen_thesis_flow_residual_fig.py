#!/usr/bin/env python3
"""
Generate thesis Figure: Flow Residual & Adaptive Threshold Visualization
  (a) Original RGB image
  (b) Dense optical flow (HSV color encoding)
  (c) Reprojected ego-motion flow (F_ego)
  (d) Flow residual heatmap (F_res = |F_flow - F_ego|)
  (e) MAD threshold histogram
  (f) Final motion dynamic probability (p_res)

Usage (must run in FastFlowNet conda env):
  conda activate FastFlowNet
  python Experiment/flow_residual/gen_thesis_flow_residual_fig.py
"""

import argparse
import cv2
import numpy as np
import os
import onnxruntime as ort
from scipy.spatial.transform import Rotation

# ── TUM fr3 camera intrinsics ──
FX, FY, CX, CY = 535.4, 539.2, 320.1, 247.6
DEPTH_FACTOR = 5000.0  # TUM depth scale: depth_meters = pixel_value / 5000

# ── FastFlowNet parameters (matching C++ code) ──
DIV_FLOW = 20.0
DIV_SIZE = 64

# ── MAD threshold parameters (matching DynamicObjectCleaner) ──
MAD_ITERATIONS = 5
MAD_SIGMA_SCALE = 2.5
MAD_MIN_PX = 1.0

# ── Residual-to-probability (matching DynamicProbEstimator) ──
SR_MIN = 0.25
SR_RATIO = 0.25

# ═══════════════════════════════════════════════════════════════
# TUM ground truth pose loading
# ═══════════════════════════════════════════════════════════════
def load_groundtruth(gt_path):
    """Load TUM ground truth: {timestamp: (tx,ty,tz,qx,qy,qz,qw)}"""
    poses = {}
    with open(gt_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            ts = float(parts[0])
            vals = [float(x) for x in parts[1:]]
            poses[ts] = vals  # tx,ty,tz,qx,qy,qz,qw
    return poses

def find_closest_pose(poses, timestamp, max_diff=0.05):
    """Find closest ground truth pose to given timestamp."""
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
    """Convert tx,ty,tz,qx,qy,qz,qw to 4x4 transformation matrix."""
    tx, ty, tz, qx, qy, qz, qw = pose
    R = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [tx, ty, tz]
    return T

# ═══════════════════════════════════════════════════════════════
# FastFlowNet inference
# ═══════════════════════════════════════════════════════════════
def pad_to_multiple(img, div):
    h, w = img.shape[:2]
    ph = (div - h % div) % div
    pw = (div - w % div) % div
    if ph == 0 and pw == 0:
        return img, 0, 0
    padded = np.pad(img, ((0, ph), (0, pw), (0, 0)), mode='constant')
    return padded, ph, pw

def infer_flow(sess, img1_bgr, img2_bgr):
    """Run FastFlowNet: two BGR images → dense flow (H, W, 2)."""
    h0, w0 = img1_bgr.shape[:2]

    # Preprocess: BGR→RGB, float [0,1], centralize
    f1 = img1_bgr[:, :, ::-1].astype(np.float32) / 255.0
    f2 = img2_bgr[:, :, ::-1].astype(np.float32) / 255.0
    mean = np.array([0.411618, 0.434631, 0.454253], dtype=np.float32)
    f1 -= mean
    f2 -= mean

    # Pad to multiple of 64
    f1p, ph1, pw1 = pad_to_multiple(f1, DIV_SIZE)
    f2p, _, _ = pad_to_multiple(f2, DIV_SIZE)

    # Stack: [1, 6, H, W]
    inp = np.concatenate([f1p, f2p], axis=2)  # (H, W, 6)
    inp = inp.transpose(2, 0, 1)[np.newaxis]   # (1, 6, H, W)

    result = sess.run(None, {sess.get_inputs()[0].name: inp})
    flow_out = result[0][0]  # (2, H/4, W/4)

    # Upsample to padded size, multiply by div_flow
    fh, fw = f1p.shape[:2]
    flow_up = cv2.resize(flow_out.transpose(1, 2, 0), (fw, fh),
                         interpolation=cv2.INTER_LINEAR)
    flow_up *= DIV_FLOW

    # Crop to original size
    flow = flow_up[:h0, :w0, :]
    return flow  # (H, W, 2)

# ═══════════════════════════════════════════════════════════════
# Ego-motion flow (reprojection using depth + relative pose)
# ═══════════════════════════════════════════════════════════════
def compute_ego_flow(depth_prev, Tcw_prev, Tcw_curr):
    """
    Compute background flow induced by camera ego-motion.
    depth_prev: (H, W) float32 in meters
    Tcw_prev/Tcw_curr: 4x4 world-to-camera transforms
    Returns: ego_flow (H, W, 2), valid_mask (H, W) uint8
    """
    h, w = depth_prev.shape[:2]
    ego_flow = np.zeros((h, w, 2), dtype=np.float32)
    valid_mask = np.zeros((h, w), dtype=np.uint8)

    Twc_prev = np.linalg.inv(Tcw_prev)
    # Relative transform: prev_cam → world → curr_cam
    T_rel = Tcw_curr @ Twc_prev  # 4x4

    R = T_rel[:3, :3]
    t = T_rel[:3, 3]

    # Vectorized: create pixel grid
    ys, xs = np.mgrid[0:h, 0:w].astype(np.float32)
    z = depth_prev

    # Mask invalid depth
    valid = (z > 0.1) & (z < 10.0) & np.isfinite(z)

    # Back-project to 3D (prev camera frame)
    X = (xs - CX) * z / FX
    Y = (ys - CY) * z / FY
    pts = np.stack([X, Y, z], axis=-1)  # (H, W, 3)

    # Transform to current camera frame
    pts_flat = pts.reshape(-1, 3).T  # (3, N)
    pts_curr = R @ pts_flat + t[:, np.newaxis]  # (3, N)
    pts_curr = pts_curr.T.reshape(h, w, 3)

    # Project to current image
    zc = pts_curr[:, :, 2]
    valid = valid & (zc > 0.01)
    u2 = FX * (pts_curr[:, :, 0] / zc) + CX
    v2 = FY * (pts_curr[:, :, 1] / zc) + CY

    ego_flow[:, :, 0] = u2 - xs
    ego_flow[:, :, 1] = v2 - ys
    valid_mask[valid] = 255

    # Zero out invalid
    ego_flow[~valid] = 0

    # Morphological closing to fill small holes in valid_mask
    kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    valid_mask = cv2.morphologyEx(valid_mask, cv2.MORPH_CLOSE, kernel_close)
    # Inpaint ego_flow in newly-valid pixels
    newly_valid = (valid_mask > 0) & (~valid)
    if np.any(newly_valid):
        inpaint_mask = newly_valid.astype(np.uint8)
        ego_flow[:,:,0] = cv2.inpaint(ego_flow[:,:,0], inpaint_mask, 3, cv2.INPAINT_TELEA)
        ego_flow[:,:,1] = cv2.inpaint(ego_flow[:,:,1], inpaint_mask, 3, cv2.INPAINT_TELEA)

    return ego_flow, valid_mask

# ═══════════════════════════════════════════════════════════════
# MAD adaptive threshold (iterative outlier rejection)
# ═══════════════════════════════════════════════════════════════
def mad_iterative_threshold(residual, valid_mask, iterations=MAD_ITERATIONS,
                            sigma_scale=MAD_SIGMA_SCALE, min_px=MAD_MIN_PX):
    """
    Iterative MAD-based threshold estimation.
    Returns: final_thr, history list of (med, mad, sigma, thr) per iteration
    """
    h, w = residual.shape[:2]
    static_mask = np.ones((h, w), dtype=bool)
    history = []

    for it in range(iterations):
        samples = residual[(valid_mask > 0) & static_mask]
        if len(samples) < 10:
            break
        med = float(np.median(samples))
        mad = float(np.median(np.abs(samples - med)))
        sigma = 1.4826 * mad
        thr = max(min_px, med + sigma_scale * sigma)
        history.append((med, mad, sigma, thr))

        # Update: mark pixels with residual > thr as dynamic
        is_moving = (residual > thr) & (valid_mask > 0)
        static_mask[is_moving] = False

    final_thr = history[-1][3] if history else min_px
    return final_thr, history


def residual_to_probability(residual, valid_mask, thr):
    """Convert residual to dynamic probability via sigmoid. Matches C++ ComputeResidualMap."""
    sr = max(SR_MIN, SR_RATIO * thr)
    p_res = 1.0 / (1.0 + np.exp(-(residual - thr) / sr))
    # Invalid pixels → 0.5 (uninformative)
    p_res[valid_mask == 0] = 0.5
    return np.clip(p_res, 1e-6, 1.0 - 1e-6).astype(np.float32)

# ═══════════════════════════════════════════════════════════════
# Flow visualization helpers
# ═══════════════════════════════════════════════════════════════
def flow_to_hsv(flow, valid_mask=None):
    """Convert (H,W,2) flow to HSV color-coded BGR image. Invalid regions → gray."""
    mag = np.sqrt(flow[:,:,0]**2 + flow[:,:,1]**2)
    ang = np.arctan2(flow[:,:,1], flow[:,:,0])
    hsv = np.zeros((*flow.shape[:2], 3), dtype=np.uint8)
    hsv[:,:,0] = ((ang + np.pi) / (2 * np.pi) * 179).astype(np.uint8)
    hsv[:,:,1] = 255
    max_mag = np.percentile(mag[mag > 0], 98) if np.any(mag > 0) else 1.0
    hsv[:,:,2] = np.clip(mag / max(max_mag, 1e-6) * 255, 0, 255).astype(np.uint8)
    bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    if valid_mask is not None:
        bgr[valid_mask == 0] = [48, 48, 48]  # dark gray for invalid
    return bgr

# ═══════════════════════════════════════════════════════════════
# Figure generation (2x3 layout)
# ═══════════════════════════════════════════════════════════════
def make_figure(img_prev_bgr, img_bgr, flow_vis, ego_vis, residual, valid_mask,
                mad_history, final_thr, p_res, output_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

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

    img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
    img_prev_rgb = cv2.cvtColor(img_prev_bgr, cv2.COLOR_BGR2RGB)
    flow_rgb = cv2.cvtColor(flow_vis, cv2.COLOR_BGR2RGB)
    ego_rgb = cv2.cvtColor(ego_vis, cv2.COLOR_BGR2RGB)

    h, w = img_bgr.shape[:2]
    import matplotlib.gridspec as gridspec

    # 2x4 layout with constrained_layout for uniform sizing
    fig, axes = plt.subplots(2, 4, figsize=(24, 10), dpi=150,
                             constrained_layout=True)

    for ax in axes.flat:
        ax.axis('off')

    # ── Top row: (a) prev, (b) curr, (c) flow, (d) ego ──
    axes[0,0].imshow(img_prev_rgb, aspect='auto')
    axes[0,0].set_title('(a) \u524d\u4e00\u5e27 $I_{t-1}$', fontproperties=zh_font)
    axes[0,1].imshow(img_rgb, aspect='auto')
    axes[0,1].set_title('(b) \u5f53\u524d\u5e27 $I_t$', fontproperties=zh_font)
    axes[0,2].imshow(flow_rgb, aspect='auto')
    axes[0,2].set_title('(c) \u7a20\u5bc6\u5149\u6d41\u573a $F_{flow}$', fontproperties=zh_font)
    axes[0,3].imshow(ego_rgb, aspect='auto')
    axes[0,3].set_title('(d) \u80cc\u666f\u5149\u6d41\u573a $F_{ego}$', fontproperties=zh_font)

    # ── Bottom row ──
    # (e) Residual heatmap
    vmax = np.percentile(residual[valid_mask > 0], 98) if np.any(valid_mask > 0) else 5.0
    res_masked = np.ma.array(residual.copy(), mask=(valid_mask == 0))
    cmap_hot = plt.cm.hot.copy()
    cmap_hot.set_bad(color='#303030')
    im_e = axes[1,0].imshow(res_masked, cmap=cmap_hot, vmin=0, vmax=vmax, aspect='auto')
    axes[1,0].set_title('(e) \u5149\u6d41\u8fd0\u52a8\u6b8b\u5dee $F_{res}$', fontproperties=zh_font)
    fig.colorbar(im_e, ax=axes[1,0], fraction=0.046, pad=0.04, label='pixels')

    # (f) MAD histogram
    axes[1,1].axis('on')
    samples = residual[(valid_mask > 0)].flatten()
    samples = samples[samples < vmax * 1.5]
    axes[1,1].hist(samples, bins=100, color='steelblue', alpha=0.7, density=True)
    if mad_history:
        n_iters = len(mad_history)
        for i, (med, mad, sigma, thr) in enumerate(mad_history):
            if i == 0:
                axes[1,1].axvline(thr, color='orange', ls='--', lw=1.2,
                                  label='$T_0$={:.2f}'.format(thr))
            elif i == n_iters - 1:
                axes[1,1].axvline(thr, color='red', ls='-', lw=2,
                                  label='$T_{{final}}$={:.2f}'.format(thr))
            else:
                alpha_v = 0.3 + 0.4 * (i / n_iters)
                axes[1,1].axvline(thr, color='red', ls=':', lw=0.8, alpha=alpha_v,
                                  label='$T_{}$={:.2f}'.format(i, thr))
    axes[1,1].legend(fontsize=7, loc='upper right')
    axes[1,1].set_xlabel('\u6b8b\u5dee\u503c (pixels)', fontproperties=zh_sm)
    axes[1,1].set_ylabel('\u5bc6\u5ea6', fontproperties=zh_sm)
    axes[1,1].set_title('(f) MAD\u81ea\u9002\u5e94\u9608\u503c\u5206\u5272', fontproperties=zh_font)

    # (g) Motion dynamic probability
    p_masked = np.ma.array(p_res, mask=(valid_mask == 0))
    cmap_jet = plt.cm.jet.copy()
    cmap_jet.set_bad(color='#303030')
    im_g = axes[1,2].imshow(p_masked, cmap=cmap_jet, vmin=0.0, vmax=1.0, aspect='auto')
    axes[1,2].set_title('(g) \u8fd0\u52a8\u52a8\u6001\u6982\u7387 $p_{res}$', fontproperties=zh_font)
    fig.colorbar(im_g, ax=axes[1,2], fraction=0.046, pad=0.04, label='$p_{res}$')

    # (h) empty
    axes[1,3].axis('off')

    plt.savefig(output_path, bbox_inches='tight', pad_inches=0.1)
    plt.close()
    print('Saved figure to:', output_path)

    # Save individual images
    base = os.path.splitext(output_path)[0]
    cv2.imwrite(base + '_a_prev.png', img_prev_bgr)
    cv2.imwrite(base + '_b_curr.png', img_bgr)
    cv2.imwrite(base + '_c_flow.png', flow_vis)
    cv2.imwrite(base + '_d_ego.png', ego_vis)
    res_save = residual.copy()
    res_save[valid_mask == 0] = 0
    res_u8 = np.clip(res_save / max(vmax, 1e-6) * 255, 0, 255).astype(np.uint8)
    res_cm = cv2.applyColorMap(res_u8, cv2.COLORMAP_HOT)
    res_cm[valid_mask == 0] = [48, 48, 48]
    cv2.imwrite(base + '_e_residual.png', res_cm)
    prob_save = p_res.copy()
    prob_save[valid_mask == 0] = 0
    prob_u8 = np.clip(prob_save * 255, 0, 255).astype(np.uint8)
    prob_cm = cv2.applyColorMap(prob_u8, cv2.COLORMAP_JET)
    prob_cm[valid_mask == 0] = [48, 48, 48]
    cv2.imwrite(base + '_g_prob.png', prob_cm)

    # (f) MAD histogram as standalone PNG
    fig_f, ax_f = plt.subplots(figsize=(6, 4), dpi=150)
    ax_f.hist(samples, bins=100, color='steelblue', alpha=0.7, density=True)
    if mad_history:
        n_iters = len(mad_history)
        for i, (med, mad, sigma, thr) in enumerate(mad_history):
            if i == 0:
                ax_f.axvline(thr, color='orange', ls='--', lw=1.2,
                             label='$T_0$={:.2f}'.format(thr))
            elif i == n_iters - 1:
                ax_f.axvline(thr, color='red', ls='-', lw=2,
                             label='$T_{{final}}$={:.2f}'.format(thr))
            else:
                alpha_v = 0.3 + 0.4 * (i / n_iters)
                ax_f.axvline(thr, color='red', ls=':', lw=0.8, alpha=alpha_v,
                             label='$T_{}$={:.2f}'.format(i, thr))
    ax_f.legend(fontsize=8, loc='upper right')
    ax_f.set_xlabel('残差值 (pixels)', fontproperties=zh_sm)
    ax_f.set_ylabel('密度', fontproperties=zh_sm)
    ax_f.set_title('(f) MAD自适应阈值分割', fontproperties=zh_font)
    fig_f.tight_layout()
    fig_f.savefig(base + '_f_mad_hist.png', bbox_inches='tight', pad_inches=0.1)
    plt.close(fig_f)

    print('Saved individual images:', base + '_[a-g]_*.png')

# ═══════════════════════════════════════════════════════════════
# TUM data loading helpers
# ═══════════════════════════════════════════════════════════════
def load_associations(assoc_path):
    """Load TUM associations: list of (ts_rgb, rgb_path, ts_depth, depth_path)."""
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
    """Find frame pair with given gap near target_ts. Returns (idx_prev, idx_curr)."""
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
# Main
# ═══════════════════════════════════════════════════════════════
def main():
    parser = argparse.ArgumentParser(description='Generate thesis flow residual figure')
    parser.add_argument('--dataset', type=str,
                        default='/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_xyz',
                        help='TUM dataset directory')
    parser.add_argument('--assoc', type=str,
                        default='/home/max/Dataset/TUM/associations/fr3_walking_xyz.txt',
                        help='Associations file')
    parser.add_argument('--target-ts', type=float, default=1341846313.789969,
                        help='Target RGB timestamp')
    parser.add_argument('--flow-model', type=str,
                        default='/home/max/DynamicSLAM/YOLOv8-ORBSLAM/FastFlowNet/export/fastflownet_things3d_dynamic.onnx',
                        help='FastFlowNet ONNX model')
    parser.add_argument('--frame-gap', type=int, default=3,
                        help='Number of frames between prev and curr (larger = more motion)')
    parser.add_argument('--output', type=str,
                        default='Experiment/flow_residual/output/thesis_fig_flow_residual.png',
                        help='Output figure path')
    args = parser.parse_args()

    # Load associations and find frame pair
    assocs = load_associations(args.assoc)
    idx_prev, idx_curr = find_frame_pair(assocs, args.target_ts, args.frame_gap)
    ts_prev, rgb_prev_rel, _, depth_prev_rel = assocs[idx_prev]
    ts_curr, rgb_curr_rel, _, depth_curr_rel = assocs[idx_curr]

    print(f'Frame prev: ts={ts_prev:.6f} {rgb_prev_rel}')
    print(f'Frame curr: ts={ts_curr:.6f} {rgb_curr_rel}')

    # Load images
    img_prev = cv2.imread(os.path.join(args.dataset, rgb_prev_rel))
    img_curr = cv2.imread(os.path.join(args.dataset, rgb_curr_rel))
    depth_prev_raw = cv2.imread(os.path.join(args.dataset, depth_prev_rel),
                                cv2.IMREAD_UNCHANGED)
    depth_prev = depth_prev_raw.astype(np.float32) / DEPTH_FACTOR

    # Load ground truth poses
    gt_path = os.path.join(args.dataset, 'groundtruth.txt')
    poses = load_groundtruth(gt_path)
    pose_prev = find_closest_pose(poses, ts_prev)
    pose_curr = find_closest_pose(poses, ts_curr)
    if pose_prev is None or pose_curr is None:
        print('ERROR: Cannot find ground truth poses')
        return

    # Pose matrices (TUM ground truth is world-to-camera: Twc, need Tcw)
    Twc_prev = pose_to_matrix(pose_prev)
    Twc_curr = pose_to_matrix(pose_curr)
    Tcw_prev = np.linalg.inv(Twc_prev)
    Tcw_curr = np.linalg.inv(Twc_curr)

    # 1. FlowNet inference
    print('Running FastFlowNet inference...')
    sess = ort.InferenceSession(args.flow_model)
    flow = infer_flow(sess, img_prev, img_curr)
    print(f'  Flow shape: {flow.shape}, range: [{flow.min():.2f}, {flow.max():.2f}]')

    # 2. Ego-motion flow
    print('Computing ego-motion flow...')
    ego_flow, valid_mask = compute_ego_flow(depth_prev, Tcw_prev, Tcw_curr)
    print(f'  Valid pixels: {np.count_nonzero(valid_mask)}/{valid_mask.size}')

    # 3. Flow residual
    diff = flow - ego_flow
    residual = np.sqrt(diff[:,:,0]**2 + diff[:,:,1]**2).astype(np.float32)
    residual[valid_mask == 0] = 0
    # Gaussian blur to smooth edge noise without creating mask artifacts
    residual_smooth = cv2.GaussianBlur(residual, (7, 7), sigmaX=2.0)
    residual_smooth[valid_mask == 0] = 0
    residual = residual_smooth
    print(f'  Residual range (valid): [{residual[valid_mask>0].min():.2f}, {residual[valid_mask>0].max():.2f}]')

    # 4. MAD adaptive threshold
    print('Running MAD iterative threshold...')
    final_thr, mad_history = mad_iterative_threshold(residual, valid_mask)
    for i, (med, mad, sigma, thr) in enumerate(mad_history):
        print(f'  iter {i}: med={med:.3f} mad={mad:.3f} sigma={sigma:.3f} thr={thr:.3f}')
    print(f'  Final threshold: {final_thr:.3f}')

    # 5. Residual → probability
    p_res = residual_to_probability(residual, valid_mask, final_thr)

    # 6. Visualize
    flow_vis = flow_to_hsv(flow)
    ego_vis = flow_to_hsv(ego_flow, valid_mask)

    make_figure(img_prev, img_curr, flow_vis, ego_vis, residual, valid_mask,
                mad_history, final_thr, p_res, args.output)


if __name__ == '__main__':
    main()
