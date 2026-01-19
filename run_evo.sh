#!/usr/bin/env bash
set -euo pipefail

# Run from repo root so relative paths work.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

usage() {
  cat <<'EOF'
Usage: ./run_evo.sh [gt|bonn|tum] [est] [kf] [out_dir] [format]

Defaults:
  gt      Txt/groundtruth.txt (or bonn/tum to use Txt/bonn_groundtruth.txt or Txt/tum_groundtruth.txt)
  est     Txt/CameraTrajectory.txt
  kf      Txt/KeyFrameTrajectory.txt
  out_dir evaluation/evo
  format  tum

Optional env vars:
  EVO_PLOT_MODE=xyz   # xyz|xy|xz|yz
  EVO_T_MAX_DIFF=0.02
  EVO_T_OFFSET=0.0
  EVO_SYNC=1          # 1 to sync to --ref (gt), 0 to skip
  EVO_SHOW=0          # 1 to open plot windows
  EVO_APE_RELATION=trans_part
  EVO_RPE_RELATION=trans_part
  EVO_RPE_DELTA=1
  EVO_RPE_UNIT=f      # f|d|r|m
  EVO_RUN_RPE=1        # 1 to run RPE, 0 to skip
  EVO_PLOT_CMAP_MIN=   # lower bound for error colormap
  EVO_PLOT_CMAP_MAX=   # upper bound for error colormap
  EVO_PLOT_CMAP_MAX_PCT=  # percentile upper bound (overrides max)
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

GT="${1:-Txt/groundtruth.txt}"
EST="${2:-Txt/CameraTrajectory.txt}"
KF="${3:-Txt/KeyFrameTrajectory.txt}"
OUT_DIR="${4:-evaluation/evo}"
FORMAT="${5:-tum}"

case "$GT" in
  bonn|Bonn)
    GT="Txt/bonn_groundtruth.txt"
    ;;
  tum|TUM)
    GT="Txt/tum_groundtruth.txt"
    ;;
esac

if ! command -v evo_ape >/dev/null 2>&1; then
  echo "ERROR: evo_ape not found in PATH." >&2
  exit 1
fi
if ! command -v evo_traj >/dev/null 2>&1; then
  echo "ERROR: evo_traj not found in PATH." >&2
  exit 1
fi

if [[ ! -f "$GT" ]]; then
  echo "ERROR: groundtruth not found: $GT" >&2
  exit 1
fi
if [[ ! -f "$EST" ]]; then
  echo "ERROR: estimate not found: $EST" >&2
  exit 1
fi

PLOT_MODE="${EVO_PLOT_MODE:-xyz}"
T_MAX_DIFF="${EVO_T_MAX_DIFF:-}"
T_OFFSET="${EVO_T_OFFSET:-}"
SYNC="${EVO_SYNC:-1}"
SHOW="${EVO_SHOW:-0}"
APE_RELATION="${EVO_APE_RELATION:-trans_part}"
RPE_RELATION="${EVO_RPE_RELATION:-trans_part}"
RPE_DELTA="${EVO_RPE_DELTA:-1}"
RPE_UNIT="${EVO_RPE_UNIT:-f}"
RUN_RPE="${EVO_RUN_RPE:-1}"
CMAP_MIN="${EVO_PLOT_CMAP_MIN:-}"
CMAP_MAX="${EVO_PLOT_CMAP_MAX:-}"
CMAP_MAX_PCT="${EVO_PLOT_CMAP_MAX_PCT:-}"

mkdir -p "$OUT_DIR"

# Always overwrite outputs without confirmation
rm -f \
  "$OUT_DIR/ape_${APE_RELATION}_camera.png" \
  "$OUT_DIR/ape_${APE_RELATION}_camera_raw.png" \
  "$OUT_DIR/ape_${APE_RELATION}_camera_map.png" \
  "$OUT_DIR/ape_${APE_RELATION}_camera.zip" \
  "$OUT_DIR/ape_${APE_RELATION}_keyframe.png" \
  "$OUT_DIR/ape_${APE_RELATION}_keyframe_raw.png" \
  "$OUT_DIR/ape_${APE_RELATION}_keyframe_map.png" \
  "$OUT_DIR/ape_${APE_RELATION}_keyframe.zip" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera_raw.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera_map.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera.zip" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe_raw.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe_map.png" \
  "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe.zip" \
  "$OUT_DIR/traj_${PLOT_MODE}.png" \
  "$OUT_DIR/traj_${PLOT_MODE}_raw.png" \
  "$OUT_DIR/traj_${PLOT_MODE}_trajectories.png" \
  "$OUT_DIR/traj_${PLOT_MODE}_xyz.png" \
  "$OUT_DIR/traj_${PLOT_MODE}_rpy.png" \
  "$OUT_DIR/traj_${PLOT_MODE}_speeds.png" \
  "$OUT_DIR/traj_xy.png" \
  "$OUT_DIR/traj_xy_trajectories.png"

ape_common=(-a --plot_mode "$PLOT_MODE" --no_warnings -r "$APE_RELATION")
if [[ "$SHOW" == "1" ]]; then
  ape_common+=(--plot)
fi
if [[ -n "$T_MAX_DIFF" ]]; then
  ape_common+=(--t_max_diff "$T_MAX_DIFF")
fi
if [[ -n "$T_OFFSET" ]]; then
  ape_common+=(--t_offset "$T_OFFSET")
fi
if [[ -n "$CMAP_MIN" ]]; then
  ape_common+=(--plot_colormap_min "$CMAP_MIN")
fi
if [[ -n "$CMAP_MAX_PCT" ]]; then
  ape_common+=(--plot_colormap_max_percentile "$CMAP_MAX_PCT")
elif [[ -n "$CMAP_MAX" ]]; then
  ape_common+=(--plot_colormap_max "$CMAP_MAX")
fi

evo_ape "$FORMAT" "$GT" "$EST" \
  "${ape_common[@]}" \
  --save_plot "$OUT_DIR/ape_${APE_RELATION}_camera.png" \
  --save_results "$OUT_DIR/ape_${APE_RELATION}_camera.zip"

if [[ -f "$KF" ]]; then
  evo_ape "$FORMAT" "$GT" "$KF" \
    "${ape_common[@]}" \
    --save_plot "$OUT_DIR/ape_${APE_RELATION}_keyframe.png" \
    --save_results "$OUT_DIR/ape_${APE_RELATION}_keyframe.zip"
fi

if [[ "$RUN_RPE" == "1" ]]; then
  rpe_common=(-a --plot_mode "$PLOT_MODE" --no_warnings -r "$RPE_RELATION" -d "$RPE_DELTA" -u "$RPE_UNIT")
  if [[ "$SHOW" == "1" ]]; then
    rpe_common+=(--plot)
  fi
  if [[ -n "$T_MAX_DIFF" ]]; then
    rpe_common+=(--t_max_diff "$T_MAX_DIFF")
  fi
  if [[ -n "$T_OFFSET" ]]; then
    rpe_common+=(--t_offset "$T_OFFSET")
  fi
  if [[ -n "$CMAP_MIN" ]]; then
    rpe_common+=(--plot_colormap_min "$CMAP_MIN")
  fi
  if [[ -n "$CMAP_MAX_PCT" ]]; then
    rpe_common+=(--plot_colormap_max_percentile "$CMAP_MAX_PCT")
  elif [[ -n "$CMAP_MAX" ]]; then
    rpe_common+=(--plot_colormap_max "$CMAP_MAX")
  fi

  evo_rpe "$FORMAT" "$GT" "$EST" \
    "${rpe_common[@]}" \
    --save_plot "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera.png" \
    --save_results "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_camera.zip"

  if [[ -f "$KF" ]]; then
    evo_rpe "$FORMAT" "$GT" "$KF" \
      "${rpe_common[@]}" \
      --save_plot "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe.png" \
      --save_results "$OUT_DIR/rpe_${RPE_RELATION}_d${RPE_DELTA}${RPE_UNIT}_keyframe.zip"
  fi
fi

traj_files=("$GT" "$EST")
if [[ -f "$KF" ]]; then
  traj_files+=("$KF")
fi

traj_common=(-a --plot_mode "$PLOT_MODE" --no_warnings)
if [[ "$SHOW" == "1" ]]; then
  traj_common+=(--plot)
fi
if [[ "$SYNC" == "1" ]]; then
  traj_common+=(--ref "$GT" --sync)
fi
if [[ -n "$T_MAX_DIFF" ]]; then
  traj_common+=(--t_max_diff "$T_MAX_DIFF")
fi
if [[ -n "$T_OFFSET" ]]; then
  traj_common+=(--t_offset "$T_OFFSET")
fi

evo_traj "$FORMAT" "${traj_files[@]}" \
  "${traj_common[@]}" \
  --save_plot "$OUT_DIR/traj_${PLOT_MODE}.png"

# Also export a 2D top-down plot for quick inspection.
traj_xy=(-a --plot_mode xy)
if [[ "$SHOW" == "1" ]]; then
  traj_xy+=(--plot)
fi
if [[ "$SYNC" == "1" ]]; then
  traj_xy+=(--ref "$GT" --sync)
fi
if [[ -n "$T_MAX_DIFF" ]]; then
  traj_xy+=(--t_max_diff "$T_MAX_DIFF")
fi
if [[ -n "$T_OFFSET" ]]; then
  traj_xy+=(--t_offset "$T_OFFSET")
fi

evo_traj "$FORMAT" "${traj_files[@]}" \
  "${traj_xy[@]}" \
  --save_plot "$OUT_DIR/traj_xy.png"
