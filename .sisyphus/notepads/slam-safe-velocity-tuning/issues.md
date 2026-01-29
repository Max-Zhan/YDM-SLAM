# Issues and Gotchas

## Issue 1: Robot Oscillation with Ultra-Low Velocities

**Symptom**: 
- Controller status: "Oscillation detected!"
- Robot cmd_vel: 0.0 (stopped)
- Global planner: SUCCESS
- Local controller: FAILURE

**Root Cause**:
MBF oscillation detection triggers when:
- Robot makes little progress toward goal
- Velocity repeatedly changes direction (oscillates)
- Happens within `oscillation_timeout` (default 10s)

With `max_vel_x = 0.03 m/s`, robot moves 0.3m in 10 seconds. If path requires correction, oscillation detector may trigger.

**Potential Fixes**:
1. Increase `oscillation_timeout` to 20-30 seconds
2. Decrease `oscillation_distance` (distance threshold for detection)
3. Relax velocity limits slightly (0.05 m/s instead of 0.03)

**Status**: Observed but not fixed (out of scope - user needs to decide acceptable trade-off)

---

## Issue 2: Multiple cmd_vel Publishers (Teleop + MBF)

**Symptom**:
```bash
$ rostopic info /cmd_vel
Publishers:
 * /turtlebot3_teleop
 * /move_base_flex
```

**Problem**:
- Both nodes can publish to `/cmd_vel` simultaneously
- Last message wins (no arbitration)
- If user is pressing keyboard keys while MBF is navigating, conflict occurs

**Impact on Testing**:
- Hard to verify if velocity limits are working
- Manual commands may override autonomous navigation

**Recommended Fix** (for user):
```bash
rosnode kill /turtlebot3_teleop
# Or stop pressing keys during autonomous navigation
```

**Status**: Identified but not fixed (user may want manual control available)

---

## Issue 3: MBF Namespace Convention Not Documented

**Problem**:
- Standard ROS move_base uses `base_local_planner` namespace
- MBF uses controller instance `name` from `controllers` list
- **No clear error message** when params aren't found - just uses C++ defaults

**Gotcha**:
Many online examples show:
```yaml
TrajectoryPlannerROS:  # Works for move_base
  max_vel_x: 0.5
```

But MBF needs:
```yaml
TrajectoryPlanner:  # Instance name from launch
  max_vel_x: 0.5
```

**Detection Method**:
```bash
# Check what MBF actually loaded:
rosparam get /move_base_flex/TrajectoryPlanner/max_vel_x

# If returns "parameter not found" → namespace mismatch
# If returns default value (e.g., 0.5) → using C++ defaults
```

**Lesson Learned**:
Always verify params are loaded at runtime, don't trust YAML syntax alone.

---

## Issue 4: Extremely Conservative Settings May Prevent Navigation

**Symptom**:
- `max_vel_x: 0.03 m/s` is **10x slower** than recommended minimum (0.3 m/s)
- `max_vel_theta: 0.05 rad/s` is **10x slower** than recommended (0.5 rad/s)

**Trade-off**:
- ✅ SLAM tracking is rock-solid (no motion blur)
- ❌ Robot may timeout on paths
- ❌ Oscillation detection triggers easily
- ❌ Navigation time is 10x longer

**From Research** (librarian agent findings):
Community-recommended "SLAM-safe" values for ORB-SLAM:
- `max_vel_theta`: 0.3 - 0.5 rad/s
- `acc_lim_theta`: 1.0 - 2.0 rad/s²
- `max_vel_x`: 0.3 - 0.5 m/s

**Our settings vs recommendations**:
| Parameter | Our Value | Recommended Min | Ratio |
|-----------|-----------|-----------------|-------|
| max_vel_x | 0.03 | 0.3 | **10x slower** |
| max_vel_theta | 0.05 | 0.3 | **6x slower** |
| acc_lim_theta | 0.05 | 1.0 | **20x slower** |

**Suggested Next Step** (if oscillation persists):
Try moderate values first:
```yaml
max_vel_x: 0.05  # Still 6x slower than recommended
max_vel_theta: 0.08  # Still 4x slower
acc_lim_x: 0.05
acc_lim_theta: 0.10
```

---

## Issue 5: No Velocity Smoother in Pipeline

**Finding**: Direct path from MBF → /cmd_vel → Gazebo.

**Implication**:
- Controller outputs 20 Hz discrete commands
- No interpolation between updates
- Sudden velocity changes possible (within acceleration limits)

**Potential Enhancement** (future):
Install `yocs_velocity_smoother`:
```yaml
accel_lim_v: 0.3 m/s²
accel_lim_w: 1.0 rad/s²
```

This would provide additional smoothing layer even if controller generates jerky commands.

**Status**: Noted for future consideration (out of current scope)

---

## Issue 6: Recovery Behaviors Commented Out

**Current State**:
```yaml
recovery_behaviors:
  - name: conservative_reset
    type: clear_costmap_recovery/ClearCostmapRecovery
  # - name: rotate_recovery  # ← COMMENTED OUT
  #   type: rotate_recovery/RotateRecovery
  - name: aggressive_reset
    type: clear_costmap_recovery/ClearCostmapRecovery
```

**Implication**:
- Robot won't try spinning in place when stuck
- Only clears costmap and retries
- May get stuck more easily

**But**:
- Rotate recovery with old config (acc_lim_th: 3.2) would break SLAM
- We updated the values to 0.05 anyway (defensive)

**Recommendation**: Leave commented out until user explicitly needs it.

---

## Summary of Unresolved Issues

1. **Oscillation detection** - needs user to adjust timeout or relax limits
2. **Teleop conflict** - user should kill teleop during autonomous nav
3. **Ultra-slow speeds** - may need relaxation if navigation fails

All config changes are correct and loaded. Next issues are tuning/usage related.
