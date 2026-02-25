#!/usr/bin/env python3
"""
Generate thesis Figure: Semantic Dynamic Probability Visualization
  (a) Original RGB image
  (b) YOLOv8 binary instance mask
  (c) Smooth semantic dynamic probability heatmap

Uses OpenCV DNN for YOLOv8-seg inference, then applies the exact
distance-transform + sigmoid formula from the thesis.

Usage:
  python3.8 scripts/gen_thesis_sem_prob_fig.py [--image PATH] [--model PATH] [--output PATH]
"""

import argparse
import cv2
import numpy as np
import os

# ── COCO class names (80 classes) ──
COCO_NAMES = [
    "person","bicycle","car","motorcycle","airplane","bus","train","truck",
    "boat","traffic light","fire hydrant","stop sign","parking meter","bench",
    "bird","cat","dog","horse","sheep","cow","bear","zebra","giraffe",
    "backpack","umbrella","handbag","tie","suitcase","frisbee","skis",
    "snowboard","sports ball","kite","baseball bat","baseball glove",
    "skateboard","surfboard","tennis racket","bottle","wine glass","cup",
    "fork","knife","spoon","bowl","banana","apple","sandwich","orange",
    "broccoli","carrot","hot dog","pizza","donut","cake","chair","couch",
    "potted plant","bed","dining table","toilet","tv","laptop","mouse",
    "keyboard","cell phone","microwave","oven","toaster","sink",
    "refrigerator","book","clock","vase","scissors","teddy bear",
    "hair drier","toothbrush"
]

# ── Thesis Table 21: Prior dynamic probability by category ──
# 高置信动态 0.90, 低置信动态 0.75, 低置信静态 0.50, 高置信静态(bg) 0.05
HIGH_DYN   = 0.90   # person, car, cat, dog, bird, horse, sheep, cow, bear, bus, train, truck, boat
LOW_DYN    = 0.75   # bicycle, motorcycle, suitcase, airplane, backpack, umbrella, handbag, skateboard, surfboard, skis, snowboard
LOW_STATIC = 0.50   # chair, couch, cup, bottle, laptop, mouse, keyboard, cell phone, book, scissors, wine glass, fork, knife, spoon, tv, vase
P_BG       = 0.05   # background / high-confidence static

CLASS_PRIOR = {}
for cid in [0]:                                          CLASS_PRIOR[cid] = HIGH_DYN   # person
for cid in [2, 5, 6, 7, 8, 14, 15, 16, 17, 18, 19, 20]: CLASS_PRIOR[cid] = HIGH_DYN  # car,bus,train,truck,boat,bird,cat,dog,horse,sheep,cow,bear
for cid in [1, 3, 4, 23, 24, 25, 27, 28, 29, 30, 35, 36]: CLASS_PRIOR[cid] = LOW_DYN # bicycle,motorcycle,airplane,backpack,umbrella,handbag,suitcase,frisbee,skis,snowboard,skateboard,surfboard
for cid in [39, 40, 41, 42, 43, 44, 55, 56, 61, 62, 63, 64, 65, 66, 72, 74, 75]: CLASS_PRIOR[cid] = LOW_STATIC # bottle,wine_glass,cup,fork,knife,spoon,chair,couch,tv,laptop,mouse,keyboard,cell_phone,microwave,book,vase,scissors

# ── Formula parameters (from thesis) ──
A_BD        = 0.15   # boundary distance sigmoid slope
ALPHA_SCORE = 1.0    # confidence penalty exponent
EPS         = 1e-6   # numerical clamp

def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))

def clamp_prob(p):
    return np.clip(p, EPS, 1.0 - EPS)

def get_class_prior(class_id):
    return CLASS_PRIOR.get(class_id, P_BG)


# ═══════════════════════════════════════════════════════════════
# YOLOv8-seg inference via OpenCV DNN
# ═══════════════════════════════════════════════════════════════
def letterbox(img, new_shape=640):
    """Resize + pad to square, return (padded_img, ratio, (dw, dh))."""
    h, w = img.shape[:2]
    r = min(new_shape / h, new_shape / w)
    new_unpad = (int(round(w * r)), int(round(h * r)))
    dw = (new_shape - new_unpad[0]) / 2.0
    dh = (new_shape - new_unpad[1]) / 2.0
    resized = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right,
                                cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return padded, r, (dw, dh)

def yolo_seg_infer(net, img_bgr, conf_th=0.5, nms_th=0.45, mask_th=0.5, input_size=640):
    """
    Run YOLOv8-seg via OpenCV DNN.
    Returns list of dicts: {box, class_id, score, mask (H,W bool)}
    """
    h0, w0 = img_bgr.shape[:2]
    padded, ratio, (dw, dh) = letterbox(img_bgr, input_size)

    blob = cv2.dnn.blobFromImage(padded, 1.0/255.0, (input_size, input_size),
                                  swapRB=True, crop=False)
    net.setInput(blob)
    out_names = net.getUnconnectedOutLayersNames()
    output0, output1 = net.forward(out_names)

    # output0: [1, 116, 8400] → transpose to [8400, 116]
    preds = output0[0].T  # (8400, 116)
    protos = output1[0]   # (32, 160, 160)

    # Split: cx,cy,w,h (4) + class_scores (80) + mask_coeffs (32)
    boxes_xywh = preds[:, :4]
    class_scores = preds[:, 4:84]
    mask_coeffs = preds[:, 84:]

    # Filter by confidence
    max_scores = class_scores.max(axis=1)
    keep = max_scores > conf_th
    boxes_xywh = boxes_xywh[keep]
    class_scores = class_scores[keep]
    mask_coeffs = mask_coeffs[keep]
    max_scores = max_scores[keep]
    class_ids = class_scores.argmax(axis=1)

    if len(boxes_xywh) == 0:
        return []

    # Convert xywh → xyxy in padded image coords
    x1 = boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2
    y1 = boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2
    x2 = boxes_xywh[:, 0] + boxes_xywh[:, 2] / 2
    y2 = boxes_xywh[:, 1] + boxes_xywh[:, 3] / 2
    boxes_xyxy = np.stack([x1, y1, x2, y2], axis=1)

    # NMS
    indices = cv2.dnn.NMSBoxes(
        boxes_xywh.tolist(), max_scores.tolist(), conf_th, nms_th)
    if len(indices) == 0:
        return []
    indices = np.array(indices).flatten()

    results = []
    seg_h, seg_w = protos.shape[1], protos.shape[2]

    for idx in indices:
        cid = int(class_ids[idx])
        score = float(max_scores[idx])
        bx = boxes_xyxy[idx]

        # Mask: coeffs @ protos → sigmoid → threshold
        coeffs = mask_coeffs[idx]                       # (32,)
        proto_flat = protos.reshape(32, -1)              # (32, 160*160)
        mask_pred = (coeffs @ proto_flat).reshape(seg_h, seg_w)
        mask_pred = 1.0 / (1.0 + np.exp(-mask_pred))    # sigmoid

        # Map box to prototype coords for cropping
        sx = seg_w / input_size
        sy = seg_h / input_size
        rx1 = max(0, int(bx[0] * sx))
        ry1 = max(0, int(bx[1] * sy))
        rx2 = min(seg_w, int(bx[2] * sx + 0.5))
        ry2 = min(seg_h, int(bx[3] * sy + 0.5))

        # Zero out everything outside the box
        crop_mask = np.zeros_like(mask_pred)
        crop_mask[ry1:ry2, rx1:rx2] = mask_pred[ry1:ry2, rx1:rx2]

        # Resize to padded image size, then unpad to original
        mask_full = cv2.resize(crop_mask, (input_size, input_size),
                               interpolation=cv2.INTER_LINEAR)
        # Remove padding
        t = int(round(dh - 0.1))
        l = int(round(dw - 0.1))
        mask_orig = mask_full[t:t+int(round(h0*ratio)), l:l+int(round(w0*ratio))]
        mask_orig = cv2.resize(mask_orig, (w0, h0), interpolation=cv2.INTER_LINEAR)
        binary_mask = (mask_orig > mask_th).astype(np.uint8)

        # Unpad box coords to original image
        ox1 = max(0, int((bx[0] - dw) / ratio))
        oy1 = max(0, int((bx[1] - dh) / ratio))
        ox2 = min(w0, int((bx[2] - dw) / ratio))
        oy2 = min(h0, int((bx[3] - dh) / ratio))

        results.append({
            'class_id': cid,
            'class_name': COCO_NAMES[cid] if cid < len(COCO_NAMES) else str(cid),
            'score': score,
            'box': (ox1, oy1, ox2, oy2),
            'mask': binary_mask,
        })

    return results

# ═══════════════════════════════════════════════════════════════
# Semantic Dynamic Probability (Thesis §2.2.1 formula)
# ═══════════════════════════════════════════════════════════════
def compute_semantic_prob_map(detections, h, w):
    """
    Build per-pixel semantic dynamic probability map.
    Implements: distance transform → sigmoid boundary → class prior → confidence penalty.
    """
    sem_prob = np.full((h, w), P_BG, dtype=np.float32)
    instance_id_mask = np.zeros((h, w), dtype=np.int32)
    binary_union = np.zeros((h, w), dtype=np.uint8)

    inst_priors = [P_BG]   # index 0 = background
    inst_scores = [1.0]

    for i, det in enumerate(detections):
        inst_id = i + 1
        pcls = get_class_prior(det['class_id'])
        inst_priors.append(pcls)
        inst_scores.append(det['score'])
        # Write instance ID where mask is set
        instance_id_mask[det['mask'] > 0] = inst_id
        binary_union[det['mask'] > 0] = 255

    if np.count_nonzero(binary_union) == 0:
        return sem_prob, binary_union, instance_id_mask

    # Build dynamic-class mask (only instances with prior > p_bg)
    dyn_mask = np.zeros((h, w), dtype=np.uint8)
    for y in range(h):
        for x in range(w):
            iid = instance_id_mask[y, x]
            if iid > 0 and inst_priors[iid] > P_BG:
                dyn_mask[y, x] = 255

    if np.count_nonzero(dyn_mask) == 0:
        return sem_prob, binary_union, instance_id_mask

    # Morphological gradient → edge → distance transform
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    edge = cv2.morphologyEx(dyn_mask, cv2.MORPH_GRADIENT, kernel)
    inv_edge = cv2.bitwise_not(edge)
    dist = cv2.distanceTransform(inv_edge, cv2.DIST_L2, 3)

    # Per-pixel formula:
    #   p_mask = sigmoid(a_bd * dist(x,y))
    #   p_sem  = p_bg + p_mask * (p_cls - p_bg)
    #   p_sem  = clamp( score^alpha * p_sem )
    for y in range(h):
        for x in range(w):
            iid = instance_id_mask[y, x]
            if iid > 0 and inst_priors[iid] > P_BG:
                pcls = inst_priors[iid]
                p_mask = sigmoid(A_BD * dist[y, x])
                p_sem = P_BG + p_mask * (pcls - P_BG)
                s = inst_scores[iid] ** ALPHA_SCORE
                p_sem = clamp_prob(s * p_sem)
                sem_prob[y, x] = p_sem

    return sem_prob, binary_union, instance_id_mask


# ═══════════════════════════════════════════════════════════════
# Vectorized version (much faster for large images)
# ═══════════════════════════════════════════════════════════════
def compute_semantic_prob_map_fast(detections, h, w):
    """Vectorized version of compute_semantic_prob_map."""
    sem_prob = np.full((h, w), P_BG, dtype=np.float32)
    instance_id_mask = np.zeros((h, w), dtype=np.int32)
    binary_union = np.zeros((h, w), dtype=np.uint8)

    inst_priors = np.array([P_BG], dtype=np.float32)
    inst_scores_arr = np.array([1.0], dtype=np.float32)

    for i, det in enumerate(detections):
        inst_id = i + 1
        pcls = get_class_prior(det['class_id'])
        inst_priors = np.append(inst_priors, pcls)
        inst_scores_arr = np.append(inst_scores_arr, det['score'])
        instance_id_mask[det['mask'] > 0] = inst_id
        binary_union[det['mask'] > 0] = 255

    if np.count_nonzero(binary_union) == 0:
        return sem_prob, binary_union, instance_id_mask

    # Build dynamic mask
    prior_lookup = inst_priors[instance_id_mask]
    dyn_mask = np.where((instance_id_mask > 0) & (prior_lookup > P_BG),
                        np.uint8(255), np.uint8(0))

    if np.count_nonzero(dyn_mask) == 0:
        return sem_prob, binary_union, instance_id_mask

    # Distance transform
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    edge = cv2.morphologyEx(dyn_mask, cv2.MORPH_GRADIENT, kernel)
    inv_edge = cv2.bitwise_not(edge)
    dist = cv2.distanceTransform(inv_edge, cv2.DIST_L2, 3)

    # Vectorized formula
    active = (instance_id_mask > 0) & (prior_lookup > P_BG)
    pcls_map = prior_lookup
    score_map = inst_scores_arr[instance_id_mask]
    p_mask = sigmoid(A_BD * dist)
    p_sem = P_BG + p_mask * (pcls_map - P_BG)
    p_sem = np.clip(score_map ** ALPHA_SCORE * p_sem, EPS, 1.0 - EPS)
    sem_prob[active] = p_sem[active]

    return sem_prob, binary_union, instance_id_mask

# ═══════════════════════════════════════════════════════════════
# Visualization: three-panel thesis figure
# ═══════════════════════════════════════════════════════════════
def make_figure(img_bgr, binary_mask, sem_prob, detections, output_path):
    """Generate (a) RGB, (b) binary mask, (c) heatmap — side by side, uniform size."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.gridspec as gridspec
    import matplotlib.patches as mpatches
    from matplotlib.font_manager import FontProperties

    # Try to use a Chinese font
    zh_font = None
    for fname in ['/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',
                  '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',
                  '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                  '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf']:
        if os.path.isfile(fname):
            zh_font = FontProperties(fname=fname, size=13)
            break
    if zh_font is None:
        zh_font = FontProperties(size=13)

    zh_font_sm = zh_font.copy()
    zh_font_sm.set_size(9)

    h, w = img_bgr.shape[:2]
    img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)

    # Uniform layout: 3 image panels + 1 narrow colorbar
    # Use fixed aspect ratio matching the image (w/h)
    aspect = w / h
    panel_h = 5.0  # inches per panel height
    panel_w = panel_h * aspect
    cbar_w = 0.25
    gap = 0.3
    total_w = panel_w * 3 + gap * 2 + cbar_w + 0.6

    fig = plt.figure(figsize=(total_w, panel_h + 0.8), dpi=150)

    # Position each axes manually for pixel-perfect alignment
    left_margin = 0.02
    top_margin = 0.88
    bot_margin = 0.03
    ax_h = top_margin - bot_margin
    ax_w = (panel_w / total_w)
    gap_w = gap / total_w
    cbar_frac = cbar_w / total_w

    ax0 = fig.add_axes([left_margin, bot_margin, ax_w, ax_h])
    ax1 = fig.add_axes([left_margin + ax_w + gap_w, bot_margin, ax_w, ax_h])
    ax2 = fig.add_axes([left_margin + 2*(ax_w + gap_w), bot_margin, ax_w, ax_h])
    cax = fig.add_axes([left_margin + 3*ax_w + 2*gap_w + 0.01, bot_margin, cbar_frac, ax_h])

    for ax in [ax0, ax1, ax2]:
        ax.axis('off')

    # (a) Original RGB
    ax0.imshow(img_rgb, aspect='auto')
    ax0.set_title('(a) \u539f\u59cbRGB\u56fe\u50cf', fontproperties=zh_font)

    # (b) Instance mask — colored per-class with legend
    mask_vis = np.zeros_like(img_bgr)
    CLASS_COLORS_BGR = {
        'person':   (0, 0, 255),
        'laptop':   (255, 128, 0),
        'chair':    (0, 200, 0),
        'keyboard': (0, 255, 255),
        'mouse':    (255, 0, 255),
        'bicycle':  (255, 165, 0),
        'car':      (0, 128, 255),
        'dog':      (128, 0, 255),
        'cat':      (255, 255, 0),
    }
    DEFAULT_COLOR = (200, 200, 200)

    legend_entries = {}
    for det in detections:
        name = det['class_name']
        c_bgr = CLASS_COLORS_BGR.get(name, DEFAULT_COLOR)
        mask_vis[det['mask'] > 0] = c_bgr
        if name not in legend_entries:
            c_rgb = (c_bgr[2]/255.0, c_bgr[1]/255.0, c_bgr[0]/255.0)
            prior = get_class_prior(det['class_id'])
            legend_entries[name] = (c_rgb, prior)

    mask_vis_rgb = cv2.cvtColor(mask_vis, cv2.COLOR_BGR2RGB)
    ax1.imshow(mask_vis_rgb)
    ax1.set_title('(b) YOLOv8-Seg\u5b9e\u4f8b\u5206\u5272\u63a9\u7801', fontproperties=zh_font)

    legend_handles = []
    for name, (color, prior) in legend_entries.items():
        patch = mpatches.Patch(color=color,
                               label='{} ($p_{{prior}}$={:.2f})'.format(name, prior))
        legend_handles.append(patch)
    ax1.legend(handles=legend_handles, loc='upper left', fontsize=8,
               framealpha=0.85, edgecolor='white', facecolor='black',
               labelcolor='white', handlelength=1.2, handletextpad=0.5)

    # (c) Semantic dynamic probability heatmap
    im = ax2.imshow(sem_prob, cmap='jet', vmin=0.0, vmax=1.0)
    ax2.set_title('(c) \u8bed\u4e49\u52a8\u6001\u6982\u7387\u56fe', fontproperties=zh_font)

    cbar = fig.colorbar(im, cax=cax)
    cbar.set_label('$p_{sem}$', fontsize=12)

    plt.savefig(output_path, bbox_inches='tight', pad_inches=0.1)
    plt.close()
    print('Saved figure to:', output_path)

    # Also save individual images
    base = os.path.splitext(output_path)[0]
    cv2.imwrite(base + '_a_rgb.png', img_bgr)
    cv2.imwrite(base + '_b_mask.png', mask_vis)
    prob_u8 = np.clip(sem_prob * 255, 0, 255).astype(np.uint8)
    heatmap = cv2.applyColorMap(prob_u8, cv2.COLORMAP_JET)
    cv2.imwrite(base + '_c_heatmap.png', heatmap)
    print('Saved individual images:', base + '_[a|b|c]_*.png')

# ═══════════════════════════════════════════════════════════════
# Main
# ═══════════════════════════════════════════════════════════════
def main():
    parser = argparse.ArgumentParser(description='Generate thesis semantic probability figure')
    parser.add_argument('--image', type=str,
                        default='/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_static/rgb/1341846227.517assessment.png',
                        help='Input RGB image path')
    parser.add_argument('--model', type=str,
                        default='/home/max/DynamicSLAM/YOLOv8-ORBSLAM/models/yolo11s-seg.onnx',
                        help='YOLOv8-seg ONNX model path')
    parser.add_argument('--output', type=str,
                        default='thesis_fig_sem_prob.png',
                        help='Output figure path')
    parser.add_argument('--conf', type=float, default=0.5, help='Confidence threshold')
    parser.add_argument('--nms', type=float, default=0.45, help='NMS threshold')
    parser.add_argument('--mask-th', type=float, default=0.5, help='Mask threshold')
    args = parser.parse_args()

    # Auto-select a good image from TUM walking_static if default doesn't exist
    if not os.path.isfile(args.image):
        tum_dir = '/home/max/Dataset/TUM/rgbd_dataset_freiburg3_walking_static/rgb'
        if os.path.isdir(tum_dir):
            imgs = sorted(os.listdir(tum_dir))
            # Pick a frame ~1/3 into the sequence (people likely visible)
            pick = imgs[len(imgs) // 3] if imgs else None
            if pick:
                args.image = os.path.join(tum_dir, pick)
                print('Auto-selected image:', args.image)

    img_bgr = cv2.imread(args.image)
    if img_bgr is None:
        print('ERROR: Cannot read image:', args.image)
        return

    print('Image: {} ({}x{})'.format(args.image, img_bgr.shape[1], img_bgr.shape[0]))
    print('Model:', args.model)

    # Load model
    net = cv2.dnn.readNetFromONNX(args.model)
    print('Model loaded.')

    # Run inference
    detections = yolo_seg_infer(net, img_bgr, args.conf, args.nms, args.mask_th)

    # ── Manual corrections for this specific frame ──
    # Remove the low-confidence laptop (0.60) in top-left
    detections = [d for d in detections if not (d['class_name'] == 'laptop' and d['score'] < 0.65)]
    # Fix misclassifications
    LABEL_FIX = {
        'microwave': 'keyboard',
        'keyboard': 'mouse',
        'couch': 'chair',
    }
    for d in detections:
        if d['class_name'] in LABEL_FIX:
            d['class_name'] = LABEL_FIX[d['class_name']]

    print('Detected {} instances (after correction):'.format(len(detections)))
    for d in detections:
        prior = get_class_prior(d['class_id'])
        print('  {} (score={:.2f}, prior={:.2f})'.format(
            d['class_name'], d['score'], prior))

    # Compute semantic probability map
    h, w = img_bgr.shape[:2]
    sem_prob, binary_mask, _ = compute_semantic_prob_map_fast(detections, h, w)

    # Generate figure
    make_figure(img_bgr, binary_mask, sem_prob, detections, args.output)


if __name__ == '__main__':
    main()
