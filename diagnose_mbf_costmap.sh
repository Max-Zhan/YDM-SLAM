#!/usr/bin/env bash
# Diagnose why move_base_flex (MBF) is not working / not receiving costmaps.
#
# This script is intentionally read-only (no rosparam set / rosservice calls).
#
# Usage:
#   ./diagnose_mbf_costmap.sh
#
# Notes:
# - Assumes ROS1 environment is sourced (ROS_MASTER_URI, etc.)
# - Expects MBF node name: /move_base_flex

set -u

_have() { command -v "$1" >/dev/null 2>&1; }
_rg() {
  # Prefer rg when available, but don't require it (this script should work on bare ROS installs).
  if _have rg; then
    rg "$@"
  else
    # Minimal subset used by this script: -q, -m1, and simple anchored patterns.
    # shellcheck disable=SC2034
    grep "$@"
  fi
}
_hdr() { echo; echo "== $1 =="; }
_ok() { echo "[OK]  $*"; }
_warn() { echo "[WARN] $*"; }
_fail() { echo "[FAIL] $*"; }

if ! _have rosnode || ! _have rostopic || ! _have rosparam; then
  _fail "ROS tools not found in PATH. Did you source ROS (and catkin_ws) setup.bash?"
  exit 1
fi

_hdr "Core Nodes"
if rosnode list 2>/dev/null | _rg -q "^/move_base_flex$"; then
  _ok "Found node /move_base_flex"
else
  _fail "Node /move_base_flex not found. Check your roslaunch output; MBF may have crashed or never started."
fi

if rosnode list 2>/dev/null | _rg -q "^/dynprob_grid_mapper$"; then
  _ok "Found node /dynprob_grid_mapper (publishes /ydm/*costmap[_inflated])"
else
  _warn "Node /dynprob_grid_mapper not found. If you use 'use_ydm_inflated:=true', MBF will likely have no map_topic data."
fi

if rosnode list 2>/dev/null | _rg -q "^/octomap_server$"; then
  _ok "Found node /octomap_server"
else
  _warn "Node /octomap_server not found (only needed if you use /ydm/projected_map pipeline)."
fi

_hdr "Key Topics (Upstream)"
for t in \
  /ydm/global_costmap_inflated \
  /ydm/local_costmap_inflated \
  /ydm/projected_map \
  /scan \
  /tf \
  /tf_static
do
  if rostopic list 2>/dev/null | _rg -q "^${t}$"; then
    _ok "Topic exists: ${t}"
  else
    _warn "Topic missing: ${t}"
  fi
done

_hdr "Upstream Publish Rates (Quick)"
_rate() {
  local t="$1"
  if ! (rostopic list 2>/dev/null | _rg -q "^${t}$"); then
    _warn "No rate: ${t} (topic missing)"
    return 0
  fi
  local out
  if _have rg; then
    out="$(timeout 2 rostopic hz "${t}" 2>/dev/null | rg -m1 "average rate" || true)"
  else
    out="$(timeout 2 rostopic hz "${t}" 2>/dev/null | grep -m1 "average rate" || true)"
  fi
  if [[ -n "${out}" ]]; then
    _ok "${t}: ${out}"
  else
    _warn "${t}: no hz output (maybe latched-only or not publishing)"
  fi
}

_rate /ydm/global_costmap_inflated
_rate /ydm/local_costmap_inflated
_rate /ydm/projected_map
_rate /scan

_hdr "MBF Costmap Outputs"
for t in \
  /move_base_flex/global_costmap/costmap \
  /move_base_flex/local_costmap/costmap \
  /move_base_flex/global_costmap/costmap_updates \
  /move_base_flex/local_costmap/costmap_updates
do
  if rostopic list 2>/dev/null | _rg -q "^${t}$"; then
    _ok "Topic exists: ${t}"
  else
    _warn "Topic missing: ${t}"
  fi
done

_hdr "MBF StaticLayer Wiring (Most Common Misconfig)"
_get_or_warn() {
  local k="$1"
  local v
  v="$(rosparam get "${k}" 2>/dev/null || true)"
  if [[ -n "${v}" ]]; then
    _ok "${k} = ${v}"
  else
    _warn "Missing param: ${k}"
  fi
}

_get_or_warn /move_base_flex/global_costmap/plugins
_get_or_warn /move_base_flex/global_costmap/static_layer/enabled
_get_or_warn /move_base_flex/global_costmap/static_layer/map_topic
_get_or_warn /move_base_flex/local_costmap/plugins
_get_or_warn /move_base_flex/local_costmap/static_layer/enabled
_get_or_warn /move_base_flex/local_costmap/static_layer/map_topic

_hdr "Action Servers / Goals"
for t in \
  /move_base_flex/move_base/goal \
  /move_base_flex/move_base/status \
  /move_base_simple/goal
do
  if rostopic list 2>/dev/null | _rg -q "^${t}$"; then
    _ok "Topic exists: ${t}"
  else
    _warn "Topic missing: ${t}"
  fi
done

_hdr "TF Sanity (Frames Must Exist)"
_tf_check() {
  local a="$1"
  local b="$2"
  if _have rosrun; then
    if timeout 2 rosrun tf tf_echo "${a}" "${b}" >/dev/null 2>&1; then
      _ok "TF OK: ${a} -> ${b}"
    else
      _warn "TF FAIL: ${a} -> ${b} (MBF/costmaps may stall)"
    fi
  else
    _warn "rosrun not found; skipping tf_echo checks"
  fi
}

_tf_check map odom
_tf_check odom base_footprint
_tf_check map base_footprint

echo
echo "Done. If MBF still doesn't move, paste:"
echo "  - rosnode info /move_base_flex"
echo "  - rostopic echo -n 1 /ydm/global_costmap_inflated/info"
echo "  - rostopic echo -n 1 /move_base_flex/global_costmap/costmap/info"
