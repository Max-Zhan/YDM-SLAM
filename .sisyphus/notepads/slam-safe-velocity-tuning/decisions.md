# Decisions Log

## 2026-01-28T15:44

### Decision 1: Use Ultra-Conservative Velocity Limits

**Context**: User reported ORB-SLAM3 tracking loss during navigation.

**Options Considered**:
1. Moderate limits (0.08 m/s linear, 0.10 rad/s angular)
2. Conservative limits (0.05 m/s, 0.08 rad/s)
3. **Ultra-conservative limits (0.03 m/s, 0.05 rad/s)** ← CHOSEN

**Rationale**:
- User's explicit request: "目前总是规划完了后就快速移动导致ORBSLAM3又跟踪失败"
- Visual SLAM is extremely sensitive to motion blur
- Better to start too slow and relax later than lose tracking
- No git commit requested, so easy to adjust

**Trade-off Accepted**:
- May cause oscillation detection (controller thinks robot is stuck)
- May trigger timeouts on long paths
- Navigation will be very slow

---

### Decision 2: Fix Namespace Mismatch First

**Context**: Background agent discovered MBF wasn't reading YAML params due to namespace mismatch.

**Options Considered**:
1. Keep `TrajectoryPlannerROS:` and modify launch file controller names
2. **Change YAML top-level keys to match launch file names** ← CHOSEN

**Rationale**:
- Changing YAML is simpler (2 files vs launch file + understanding MBF behavior)
- Launch file pattern is standard MBF practice
- YAML keys are arbitrary, launch file names have semantic meaning

**Impact**:
- **This was the root cause of "改了没用"** - previous edits were being ignored
- After fix, params loaded correctly

---

### Decision 3: Also Tune TEB Planner (Even Though Disabled)

**Context**: TEB planner exists in config but `use_teb:=false` by default.

**Options Considered**:
1. Only fix TrajectoryPlanner (the active one)
2. **Fix both TrajectoryPlanner and TEB** ← CHOSEN

**Rationale**:
- Consistency across configs
- If user switches to TEB later, same problem would occur
- Minimal extra effort (same edits)

---

### Decision 4: No Git Commit (Per User Request)

**Context**: User said "but not create a git commit" after viewing plan.

**Action**: Skipped all commit-related tasks.

**Rationale**:
- User wants to test first
- May need further adjustments
- Easy to commit manually later if satisfied

---

### Decision 5: Reduce Recovery Behavior Speeds (Even Though Commented Out)

**Context**: `rotate_recovery` is commented out in recovery behaviors list, but its config block exists.

**Options Considered**:
1. Ignore it (not active)
2. **Update the values** ← CHOSEN

**Rationale**:
- If user enables it later, high values (acc_lim_th: 3.2) would immediately break SLAM
- Background research found rotate_recovery is a common "hidden killer" for visual SLAM
- Defensive configuration

---

## Decision Review

All decisions made were aligned with:
1. **User's primary goal**: Prevent ORB-SLAM3 tracking loss
2. **Root cause fix**: MBF namespace mismatch (critical discovery)
3. **Conservative approach**: Start slow, can relax later
4. **No commit**: User requested testing first
