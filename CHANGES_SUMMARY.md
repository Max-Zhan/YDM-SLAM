# 代码修改总结

## 已完成的修改

### 1. 代码文件修改
**文件**: `ros_ws/src/ydm_exploration_planner/src/ydm_frontier_explorer.cpp`

#### 修改1: 参数加载 (行145-152)
```cpp
pnh_.param<double>("lambda_heading", lambda_heading_, 30.0);
pnh_.param<double>("max_yaw_change", max_yaw_change_, 1.047);          // 60度
pnh_.param<double>("yaw_change_penalty_factor", yaw_change_penalty_factor_, 150.0);
pnh_.param<bool>("enable_path_smoothing", enable_path_smoothing_, true);
pnh_.param<int>("path_smooth_iterations", path_smooth_iterations_, 5);
```

#### 修改2: ComputeStance优先前方 (行568-598)
```cpp
// 优先搜索前方角度，减少大幅度旋转
std::vector<double> angle_offsets;
const double step = stance_angle_step_deg_ * M_PI / 180.0;

// 构建角度偏移列表，优先搜索小角度偏移（前方）
angle_offsets.push_back(0.0);
for (int i = 1; i < 24; ++i) {
    double angle_off = i * step;
    if (angle_off > M_PI) break;
    // 交替添加正负角度，但优先小角度
    angle_offsets.push_back(angle_off);
    angle_offsets.push_back(-angle_off);
}
```

#### 修改3: 强化heading_penalty (行2019-2029)
```cpp
// 强化角度惩罚：基础惩罚 + 超限额外惩罚
double heading_penalty = lambda_heading_ * heading_error;
if (heading_error > max_yaw_change_) {
    // 超过最大角度变化时施加二次惩罚
    double excess_angle = heading_error - max_yaw_change_;
    heading_penalty += yaw_change_penalty_factor_ * excess_angle * excess_angle;
}
```

#### 修改4: 路径平滑 (行1740-1790)
```cpp
// 路径平滑：移除冗余点并插入中间点，减少锯齿状路径
if (enable_path_smoothing_ && path_world.size() > 2) {
    SmoothPath(costmap, meta, path_world);
}

void SmoothPath(...) {
    for (int iter = 0; iter < path_smooth_iterations_; ++iter) {
        // 中点平滑
        p_smooth.x = 0.25 * path[i-1].x + 0.5 * path[i].x + 0.25 * path[i+1].x;
        p_smooth.y = 0.25 * path[i-1].y + 0.5 * path[i].y + 0.25 * path[i+1].y;
    }
}
```

#### 修改5: 目标切换角度约束 (行2345-2355)
```cpp
const double switch_angle_change = std::abs(NormalizeAngle(switch_heading - robot_yaw));

// 防止切换到需要大幅度旋转的目标
bool allow_switch = ((time_since_last > 5.0) || (dist_change > 2.0)) && 
                    (switch_angle_change < max_yaw_change_ * 1.5);
```

#### 修改6: 成员变量 (行2440-2447)
```cpp
double max_yaw_change_ = 1.047;            // 60度
double yaw_change_penalty_factor_ = 150.0;
bool enable_path_smoothing_ = true;
int path_smooth_iterations_ = 5;
```

### 2. 配置文件修改
**文件**: `ros_ws/src/ydm_exploration_planner/config/exploration.yaml`

```yaml
lambda_heading: 60.0        # 提升到60 (原30)
max_yaw_change: 1.047       # 新增：60度 (1.047 rad)
yaw_change_penalty_factor: 150.0  # 新增：超限惩罚
enable_path_smoothing: true       # 新增：启用路径平滑
path_smooth_iterations: 5         # 新增：平滑迭代次数
```

## 技术原理

### 四层防护机制
1. **Stance选择层**: 优先搜索前方位置，避免选择需要大幅转向的观测点
2. **评分层**: 对超过60度的目标施加二次惩罚，显著降低其优先级
3. **规划层**: 对RRT*路径进行平滑，减少锯齿和急转弯
4. **切换层**: 禁止切换到需要>90度旋转的新目标

### 数学模型
```
heading_penalty = λ_h * |Δθ|,  if |Δθ| ≤ θ_max
                = λ_h * |Δθ| + k * (|Δθ| - θ_max)²,  if |Δθ| > θ_max

其中:
  λ_h = 60.0 (lambda_heading)
  θ_max = 1.047 rad (max_yaw_change, 60度)
  k = 150.0 (yaw_change_penalty_factor)
```

### 参考来源
基于 `gitcode/kr_3d_active_ms_slam/exploration_planner` 中的 `heading_planner.cpp`:
- yaw_rate 二次惩罚机制
- Dijkstra 综合评分思想

## 编译与验证

### 编译命令
```bash
cd /home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws
catkin_make --pkg ydm_exploration_planner
```

**编译结果**: ✅ 成功

### 测试命令
```bash
# 运行测试脚本
./test_rotation_fix.sh

# 实际测试
./scripts/run_ros.sh --with-slam
```

### 监控指标
```bash
# 监控目标角度变化
rostopic echo /ydm_frontier_explorer/selected_goal

# 监控ORB-SLAM状态
rostopic echo /orb_slam3/tracking_state

# 监控角速度
rostopic echo /cmd_vel | grep angular
```

## 预期效果

### 定量指标
- 目标切换角度变化: **< 90度** (原可能180度)
- 机器人角速度: **< 0.5 rad/s** (约28度/秒)
- ORB-SLAM跟踪稳定性: **> 95%** (原可能 < 80%)
- 特征点数量: **稳定在100+** (原可能波动到 < 50)

### 定性改善
- ✅ 点云密度更均匀
- ✅ 墙体对齐更平直
- ✅ 动静态分离更准确
- ✅ 探索路径更平滑
- ✅ 目标切换更稳定

## 参数调优

### 如果SLAM仍然丢帧
```yaml
lambda_heading: 80.0        # 进一步提升
max_yaw_change: 0.785       # 降低到45度
yaw_change_penalty_factor: 200.0
```

### 如果探索过于保守
```yaml
lambda_heading: 40.0        # 适当降低
max_yaw_change: 1.309       # 放宽到75度
yaw_change_penalty_factor: 100.0
```

### 根据环境调整
**开阔环境（大房间）**:
```yaml
path_smooth_iterations: 3
max_yaw_change: 1.309
```

**狭窄环境（走廊）**:
```yaml
path_smooth_iterations: 7
max_yaw_change: 0.785
lambda_heading: 80.0
```

## 文件清单

### 修改的文件
1. ✅ `ros_ws/src/ydm_exploration_planner/src/ydm_frontier_explorer.cpp`
2. ✅ `ros_ws/src/ydm_exploration_planner/config/exploration.yaml`

### 新增的文件
3. ✅ `SLAM_ROTATION_FIX.md` (详细文档)
4. ✅ `test_rotation_fix.sh` (测试脚本)
5. ✅ `CHANGES_SUMMARY.md` (本文件)

## 后续改进建议

如果上述方案效果仍不理想，可考虑：

1. **局部规划器参数**:
   - TEB的 `max_vel_theta` 和 `acc_lim_theta`
   
2. **动态检测阈值**:
   - `YDM_YOLO_CONF_THRESHOLD`
   - `YDM_DYNPROB_TAU_DROP`

3. **ORB-SLAM3特征提取**:
   - `ORBextractor.nFeatures`
   - `ORBextractor.scaleFactor`

4. **更高级的路径平滑**:
   - B样条平滑
   - 时间最优轨迹规划 (TOPP-RA)

## 联系与支持

- 详细文档: `SLAM_ROTATION_FIX.md`
- 测试脚本: `test_rotation_fix.sh`
- 仓库参考: `AGENTS.md`

---

**最后更新**: 2026年2月1日
**状态**: ✅ 编译成功，待实际测试验证
