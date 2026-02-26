#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# ── Configuration ──────────────────────────────────────────────
RUNS_PER_DATASET=${RUNS_PER_DATASET:-3}
DATA_RECORD="$SCRIPT_DIR/Data_Record"

# Dataset definitions: name | yaml | dataset_path | association_file
DATASETS=(
  "fr3_walking_xyz|TUM3.yaml|rgbd_dataset_freiburg3_walking_xyz|fr3_walking_xyz.txt"
  "fr3_walking_static|TUM3.yaml|rgbd_dataset_freiburg3_walking_static|fr3_walking_static.txt"
  "fr3_sitting_xyz|TUM3.yaml|rgbd_dataset_freiburg3_sitting_xyz|fr3_sitting_xyz.txt"
  "fr3_sitting_static|TUM3.yaml|rgbd_dataset_freiburg3_sitting_static|fr3_sitting_static.txt"
  "fr2_desk_with_person|TUM2.yaml|rgbd_dataset_freiburg2_desk_with_person|fr2_desk_with_person.txt"
)

# ── Source run_dynamic.sh env vars (without executing SLAM) ────
source_env() {
  # Export all YDM_* vars from run_dynamic.sh without running the binary
  # Use sed to replace $SCRIPT_DIR with actual path since eval won't expand it
  eval "$(grep '^export YDM_' "$SCRIPT_DIR/run_dynamic.sh" | sed "s|\$SCRIPT_DIR|$SCRIPT_DIR|g")"
  # ── 极致性能模式 ──
  export YDM_NO_VIEWER=1
  export YDM_VIEW_DEBUG=0
  export YDM_VIEW_DEBUG_SAVE=0
  export YDM_DRAW_DYNPROB=0
  export YDM_ROS=0
  export YDM_DIAG_LOG=0
  export YDM_DYNPROB_LOG=0
  export YDM_REF_DEBUG=0
  export YDM_DEBUG_SCHED=0
  export YDM_DEBUG_DYNAMIC=0
  export YDM_VERBOSE=0
  export YDM_DYNPROB_MASK_STATS=0
  export YDM_PERF_TIMING=1
  export YDM_FLOW_NET_SCALE=0.5
}

# ── Run single SLAM experiment ─────────────────────────────────
run_slam() {
  local yaml="$1" dataset_path="$2" assoc_file="$3"
  local tum_base="/home/max/Dataset/TUM"

  # Copy groundtruth
  cp "$tum_base/$dataset_path/groundtruth.txt" "$SCRIPT_DIR/Txt/groundtruth.txt"

  # Run SLAM (non-interactive, no viewer)
  timeout 600 ./Examples/RGB-D/rgbd_tum \
    Vocabulary/ORBvoc.txt \
    "Examples/RGB-D/$yaml" \
    "$tum_base/$dataset_path" \
    "$tum_base/associations/$assoc_file" \
    "" 2>&1 || true
}

# ── Run evo evaluation and capture RMSE ────────────────────────
run_evo_eval() {
  local out_dir="$1"
  EVO_SHOW=0 ./run_evo.sh \
    "Txt/groundtruth.txt" \
    "Txt/CameraTrajectory.txt" \
    "Txt/KeyFrameTrajectory.txt" \
    "$out_dir" \
    tum 2>&1
}

# ── Extract APE RMSE from evo zip ──────────────────────────────
extract_rmse() {
  local zip_file="$1"
  if [[ -f "$zip_file" ]]; then
    python3 -c "
import json, zipfile, sys
with zipfile.ZipFile('$zip_file') as z:
    with z.open('stats.json') as f:
        stats = json.load(f)
        print(f\"{stats.get('rmse', 999.0):.6f}\")
" 2>/dev/null || echo "999.0"
  else
    echo "999.0"
  fi
}

# ── Extract mean FPS from SLAM log ─────────────────────────────
extract_fps() {
  local log_file="$1"
  if [[ -f "$log_file" ]]; then
    local mean_time
    mean_time=$(grep "mean tracking time:" "$log_file" | tail -1 | awk '{print $NF}')
    if [[ -n "$mean_time" && "$mean_time" != "0" ]]; then
      python3 -c "print(f'{1.0/float(\"$mean_time\"):.1f}')" 2>/dev/null || echo "N/A"
    else
      echo "N/A"
    fi
  else
    echo "N/A"
  fi
}

# ── Save run config snapshot ───────────────────────────────────
save_config() {
  local dest="$1"
  env | grep '^YDM_' | sort > "$dest/run_config.txt"
  echo "# Saved at: $(date)" >> "$dest/run_config.txt"
}

# ── Main loop ──────────────────────────────────────────────────
source_env

echo ""
echo "╔══════════════════════════════════════════════╗"
echo "║   YDM-SLAM Multi-Dataset Experiment          ║"
echo "║   Runs per dataset: $RUNS_PER_DATASET                        ║"
echo "╚══════════════════════════════════════════════╝"
echo ""

SUMMARY_FILE="$DATA_RECORD/experiment_summary.txt"
mkdir -p "$DATA_RECORD"
echo "YDM-SLAM Experiment Summary - $(date)" > "$SUMMARY_FILE"
echo "==========================================" >> "$SUMMARY_FILE"

for entry in "${DATASETS[@]}"; do
  IFS='|' read -r name yaml dataset_path assoc_file <<< "$entry"

  echo ""
  echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
  echo "  Dataset: $name"
  echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

  best_rmse="999.0"
  best_run=0
  ds_dir="$DATA_RECORD/$name"
  mkdir -p "$ds_dir"

  for run in $(seq 1 "$RUNS_PER_DATASET"); do
    echo "  Run $run/$RUNS_PER_DATASET ..."
    run_dir="$ds_dir/run_$run"
    mkdir -p "$run_dir/evo"

    # Run SLAM
    run_slam "$yaml" "$dataset_path" "$assoc_file" > "$run_dir/slam_log.txt" 2>&1

    # Copy raw trajectories
    cp -f Txt/CameraTrajectory.txt "$run_dir/" 2>/dev/null || true
    cp -f Txt/KeyFrameTrajectory.txt "$run_dir/" 2>/dev/null || true
    cp -f Txt/groundtruth.txt "$run_dir/" 2>/dev/null || true

    # Copy diag log if exists
    if [[ -f "$DATA_RECORD/ydm_diag.csv" ]]; then
      cp -f "$DATA_RECORD/ydm_diag.csv" "$run_dir/" 2>/dev/null || true
    fi

    # Run evo evaluation
    run_evo_eval "$run_dir/evo" > "$run_dir/evo_log.txt" 2>&1 || true

    # Extract RMSE
    rmse=$(extract_rmse "$run_dir/evo/ape_trans_part_camera.zip")
    fps=$(extract_fps "$run_dir/slam_log.txt")
    echo "    APE RMSE: $rmse  |  FPS: $fps"
    echo "$rmse" > "$run_dir/ape_rmse.txt"
    echo "$fps" > "$run_dir/fps.txt"

    # Track best
    if python3 -c "exit(0 if float('$rmse') < float('$best_rmse') else 1)" 2>/dev/null; then
      best_rmse="$rmse"
      best_run="$run"
    fi
  done

  # Compute average FPS across all runs
  total_fps=0; fps_count=0
  for run in $(seq 1 "$RUNS_PER_DATASET"); do
    run_fps=$(cat "$ds_dir/run_$run/fps.txt" 2>/dev/null || echo "N/A")
    if [[ "$run_fps" != "N/A" ]]; then
      total_fps=$(python3 -c "print(float('$total_fps')+float('$run_fps'))")
      fps_count=$((fps_count+1))
    fi
  done
  if [[ "$fps_count" -gt 0 ]]; then
    avg_fps=$(python3 -c "print(f'{float(\"$total_fps\")/int(\"$fps_count\"):.1f}')")
  else
    avg_fps="N/A"
  fi

  # Copy best run to top-level dataset dir
  echo "  Best: run_$best_run (RMSE=$best_rmse)  |  Avg FPS: $avg_fps"
  if [[ "$best_run" -gt 0 ]]; then
    cp -f "$ds_dir/run_$best_run/CameraTrajectory.txt" "$ds_dir/" 2>/dev/null || true
    cp -f "$ds_dir/run_$best_run/KeyFrameTrajectory.txt" "$ds_dir/" 2>/dev/null || true
    cp -f "$ds_dir/run_$best_run/groundtruth.txt" "$ds_dir/" 2>/dev/null || true
    cp -f "$ds_dir/run_$best_run/ydm_diag.csv" "$ds_dir/" 2>/dev/null || true
    cp -rf "$ds_dir/run_$best_run/evo/"* "$ds_dir/" 2>/dev/null || true
    echo "$best_rmse" > "$ds_dir/best_ape_rmse.txt"
    echo "best_run=$best_run" > "$ds_dir/best_run.txt"
    echo "best_rmse=$best_rmse" >> "$ds_dir/best_run.txt"
    echo "avg_fps=$avg_fps" >> "$ds_dir/best_run.txt"
    save_config "$ds_dir"
  fi

  echo "  $name: best_rmse=$best_rmse (run $best_run) avg_fps=$avg_fps" >> "$SUMMARY_FILE"
done

echo ""
echo "╔══════════════════════════════════════════════╗"
echo "║   Experiment Complete                         ║"
echo "╚══════════════════════════════════════════════╝"
echo ""
cat "$SUMMARY_FILE"
