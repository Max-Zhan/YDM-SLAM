# SLAM-Safe Velocity Tuning - Learnings

## Session: 2026-01-28T15:44

### Critical Discovery: MBF Controller Namespace Mismatch

**Problem**: User reported "改了 yaml 但还是跑很快" - configuration changes had no effect.

**Root Cause**: Move Base Flex (MBF) controller parameter namespace mismatch.

**What was happening**:
- Launch file defined controller instances: `TrajectoryPlanner` and `TEB`
- YAML files used class names: `TrajectoryPlannerROS:` and `TebLocalPlannerROS:`
- MBF looks for params at: `/move_base_flex/{instance_name}/`
- Params were loaded at: `/move_base_flex/{class_name}/`
- **Result**: MBF couldn't find custom params, used C++ defaults (0.5 m/s linear, 1.0 rad/s angular)

**Solution Applied**:
```yaml
# Before (WRONG):
TrajectoryPlannerROS:
  max_vel_x: 0.03

# After (CORRECT):
TrajectoryPlanner:
  max_vel_x: 0.03
```

**Verification**:
```bash
rosparam get /move_base_flex/TrajectoryPlanner/max_vel_x
# Returns: 0.03 ✓
```

---

## Current Robot State (as of 6090s sim time)

### Planning Status
- **Global Planner**: SUCCESS - "Plan found" (status 3)
- **Local Controller**: FAILED - "Oscillation detected!" (status 4)
- **Current cmd_vel**: `linear.x=0.0, angular.z=0.0` (stopped)

### Active Nodes
- ✓ ORB-SLAM3 (`rgbd_ros`)
- ✓ move_base_flex
- ✓ ydm_frontier_explorer
- ✓ turtlebot3_teleop (keyboard control - potential conflict)
- ✓ Gazebo simulation

### Parameters Loaded Successfully
```yaml
TrajectoryPlanner:
  max_vel_x: 0.03 m/s ✓
  max_vel_theta: 0.05 rad/s ✓
  acc_lim_x: 0.03 m/s² ✓
  acc_lim_theta: 0.05 rad/s² ✓
  min_in_place_vel_theta: 0.02 rad/s ✓
  escape_vel: -0.02 m/s ✓
  sim_time: 2.0 s ✓
```

**All ultra-conservative velocity limits are correctly loaded.**

---

## Issues Identified

### 1. Oscillation Detection
- Controller reports: "Oscillation detected!"
- Robot is stuck in place (cmd_vel = 0)
- **Possible causes**:
  - Ultra-low velocity limits prevent effective movement
  - Robot can't make progress toward goal within oscillation timeout
  - May need to adjust `oscillation_timeout` or `oscillation_distance`

### 2. Multiple cmd_vel Publishers
- `/move_base_flex` (autonomous)
- `/turtlebot3_teleop` (manual keyboard)
- **Risk**: Conflicting commands if both active

### 3. Ultra-Conservative Limits Trade-off
- **Pro**: SLAM tracking stable (no motion blur)
- **Con**: Robot may be too slow to navigate effectively
- **Con**: May trigger oscillation/timeout failures

---

## Files Modified

1. **ros_ws/src/ydm_move_base_demo/config/base_local_planner.yaml**
   - Changed top-level key: `TrajectoryPlannerROS:` → `TrajectoryPlanner:`
   - max_vel_x: 0.5 → 0.03
   - max_vel_theta: 1.0 → 0.05
   - acc_lim_x: 1.0 → 0.03
   - acc_lim_theta: 2.0 → 0.05

2. **ros_ws/src/ydm_move_base_demo/config/teb_local_planner.yaml**
   - Changed top-level key: `TebLocalPlannerROS:` → `TEB:`
   - max_vel_x: 0.08 → 0.03
   - max_vel_theta: 0.12 → 0.05
   - acc_lim_x: 0.15 → 0.03
   - acc_lim_theta: 0.25 → 0.05

3. **ros_ws/src/ydm_move_base_demo/config/mbf_recovery_behaviors.yaml**
   - acc_lim_th: 3.2 → 0.05
   - max_rotational_vel: 0.1 → 0.05
   - min_rotational_vel: 0.05 → 0.02

---

## Recommendations for Next Steps

### Option A: Relax Limits Slightly (if oscillation persists)
```yaml
max_vel_x: 0.05  # Up from 0.03
max_vel_theta: 0.08  # Up from 0.05
```

### Option B: Increase Oscillation Tolerance
```yaml
# In mbf_costmap_nav_params.yaml
oscillation_timeout: 20.0  # Up from 10.0
oscillation_distance: 0.3  # Down from 0.5
```

### Option C: Kill Teleop (if not needed)
```bash
rosnode kill /turtlebot3_teleop
```

---

## External Research Findings

### From Librarian Agent (SLAM-safe navigation tuning):

**Key Insight**: Visual SLAM (ORB-SLAM3) is most sensitive to:
1. **Rapid rotation** - causes motion blur, feature displacement
2. **High acceleration** - sudden starts/stops break tracking

**Recommended ranges from community**:
- `acc_lim_theta`: 0.5 - 1.5 rad/s² (we use 0.05 - very conservative)
- `max_vel_theta`: 0.3 - 0.5 rad/s (we use 0.05 - very conservative)
- `acc_lim_x`: 0.5 - 1.0 m/s² (we use 0.03 - very conservative)

**Our settings are 10x more conservative than recommended minimums** - this explains oscillation issues.

### From Explore Agent (velocity overrides):

**Finding**: No cmd_vel multiplexing, throttling, or smoothing nodes detected.
- No twist_mux
- No velocity_smoother
- No topic_tools throttle
- Direct path: move_base_flex → /cmd_vel → Gazebo

**Implication**: All velocity limiting must come from planner config (which we've set correctly).

---

## Known MBF Behaviors

### Controller Instance vs Class Name
- MBF uses `controllers` list with `name` + `type`
- `name` determines parameter namespace
- `type` determines plugin class to load
- **Parameters must be under `name`, not `type`**

### Example from launch file:
```xml
<rosparam param="controllers">
  - name: "TrajectoryPlanner"        # ← param namespace
    type: "base_local_planner/TrajectoryPlannerROS"  # ← plugin class
</rosparam>
```

**Params loaded from YAML must use top-level key = `name`**

---

## Test Results

### Parameter Verification ✓
```bash
$ rosparam get /move_base_flex/TrajectoryPlanner/max_vel_x
0.03

$ rosparam get /move_base_flex/TrajectoryPlanner/max_vel_theta
0.05
```

### Runtime Observation
- Global planner: SUCCESS
- Local controller: OSCILLATION FAILURE
- cmd_vel output: 0 (stopped)
- SLAM tracking: STABLE (camera_pose publishing at ~30Hz)

---

## Conclusion

**Velocity tuning successful** - parameters are loaded and applied.

**New problem**: Robot too slow to navigate (oscillation detection).

**Next action needed**: Balance between SLAM stability and navigation capability.
