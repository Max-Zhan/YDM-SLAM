# YdmThetaStar 全局规划器诊断报告

## 问题：全局规划效果差

### 1. 当前配置分析

#### 规划器参数 (从ROS参数服务器)
```yaml
# 未知空间处理
allow_unknown: true
unknown_ratio_max: 0.65      # 路径中最大未知比例65%
max_unk_run: 2.0             # 连续未知区域最大2m
unknown_total_max: 8.0       # 路径总未知长度最大8m

# 代价阈值
lethal_cost: 253             # 致命障碍物阈值
neutral_cost: 50             # 中性代价

# 路径优化
smooth_path: true
smooth_factor: 0.3

# 性能
max_planning_time: 5.0       # 最大规划时间5秒
use_dijkstra: false          # 使用Theta*算法
```

#### 代码中的硬编码参数 (ydm_theta_star_planner.cpp)
```cpp
free_th_ = 25;               # 自由空间阈值 (默认值)
lethal_th_ = 100;            # 致命障碍物阈值 (默认值)
lambda_dyn_ = 50.0;          # 动态惩罚系数 (默认值)
unknown_ratio_max_ = 0.20;   # 未知比例上限 (默认值，被ROS参数覆盖为0.65)
max_unk_run_ = 1.0;          # 连续未知上限 (默认值，被ROS参数覆盖为2.0)
unknown_total_max_ = 3.0;    # 总未知上限 (默认值，被ROS参数覆盖为8.0)
```

### 2. 潜在问题分析

#### 问题1: 参数不一致 ⚠️
**代码默认值 vs ROS参数值存在巨大差异**:
- `unknown_ratio_max`: 0.20 (代码) → 0.65 (ROS) - **增加了3.25倍**
- `max_unk_run`: 1.0m (代码) → 2.0m (ROS) - **增加了2倍**
- `unknown_total_max`: 3.0m (代码) → 8.0m (ROS) - **增加了2.67倍**

**影响**: 过于宽松的未知空间约束可能导致规划器生成穿过大量未知区域的路径，在实际执行时遇到障碍物。

#### 问题2: 阈值配置可能不匹配 ⚠️
**代码中的阈值**:
```cpp
free_th_ = 25;      // 代价 <= 25 认为是自由空间
lethal_th_ = 100;   // 代价 >= 100 认为是致命障碍物
```

**ROS参数中的阈值**:
```yaml
lethal_cost: 253    // 与代码中的 lethal_th_=100 不一致！
```

**问题**: 代码使用 `lethal_th_=100` 判断障碍物，但ROS参数设置 `lethal_cost=253`。这个参数可能没有被使用，或者用于其他目的。

#### 问题3: Costmap数据源状态 ✅
**发布频率**:
- `/ydm/global_costmap_inflated`: ~3.1 Hz ✅
- `/ydm/global_static`: ~3.1 Hz ✅
- `/ydm/global_dyn`: ~3.2 Hz ✅

**地图尺寸**:
- 分辨率: 0.1m
- 尺寸: 800x800 cells = 80m x 80m

**状态**: Costmap正在正常发布，数据源没有问题。

#### 问题4: 动态惩罚系数可能过高 ⚠️
```cpp
lambda_dyn_ = 50.0;  // 动态惩罚系数
dyn_penalty = lambda_dyn_ * GetDynProb(dyn_grid_, meta, nx, ny) * meta.resolution;
```

**计算示例**:
- 如果某个cell的动态概率为0.5 (50%动态)
- 分辨率为0.1m
- 动态惩罚 = 50.0 * 0.5 * 0.1 = 2.5m 等效距离

**影响**: 过高的动态惩罚可能导致规划器过度避开动态区域，即使这些区域实际上是可通行的。

#### 问题5: 路径约束检查过于严格 ⚠️
```cpp
bool CheckPathConstraints(...) {
    // 检查未知空间比例
    if (unk_ratio > unknown_ratio_max_) {
        return false;  // 拒绝路径
    }
    // 检查连续未知长度
    if (max_unk_run > max_unk_run_) {
        return false;  // 拒绝路径
    }
    // 检查总未知长度
    if (unknown_total_max_ > 0.0 && unk_total > unknown_total_max_) {
        return false;  // 拒绝路径
    }
}
```

**问题**: 即使Theta*算法找到了路径，如果路径不满足这些约束，也会被拒绝。在探索未知环境时，这可能导致无法规划到远处的目标。

### 3. 规划失败的可能原因

#### 原因A: Costmap数据质量问题
- **地图为空**: 如果SLAM没有建立足够的地图，costmap可能大部分是未知区域
- **障碍物过多**: 过度保守的障碍物标记导致可行路径被阻塞
- **膨胀过度**: 障碍物膨胀半径过大，导致狭窄通道被封闭

#### 原因B: 参数配置不当
- **未知空间约束过严**: 虽然ROS参数放宽了，但仍可能不够
- **动态惩罚过高**: 导致规划器避开所有有动态概率的区域
- **阈值不匹配**: `lethal_th_=100` 可能与实际costmap值不匹配

#### 原因C: 目标点不可达
- **目标在障碍物上**: 目标点被标记为致命障碍物
- **目标在未知区域**: 目标点在未探索区域，路径被约束拒绝
- **目标超出地图范围**: 80m x 80m的地图可能不够大

### 4. 建议的修复方案

#### 方案1: 放宽未知空间约束 (推荐首先尝试)
```bash
# 修改 move_base_flex_ydm.launch 中的参数
rosparam set /move_base_flex/YdmThetaStar/unknown_ratio_max 0.80  # 从0.65增加到0.80
rosparam set /move_base_flex/YdmThetaStar/max_unk_run 3.0         # 从2.0增加到3.0
rosparam set /move_base_flex/YdmThetaStar/unknown_total_max 12.0  # 从8.0增加到12.0
```

#### 方案2: 降低动态惩罚系数
```bash
# 需要修改代码或添加ROS参数支持
# 在 ydm_theta_star_planner.cpp:45 添加:
pnh.param<double>("lambda_dyn", lambda_dyn_, 20.0);  # 从50.0降低到20.0
```

#### 方案3: 调整阈值匹配
```bash
# 确保阈值与实际costmap值匹配
rosparam set /move_base_flex/YdmThetaStar/free_th 25
rosparam set /move_base_flex/YdmThetaStar/lethal_th 100
```

#### 方案4: 增加地图尺寸
```bash
# 修改 dynprob_grid_mapper 的参数
# 在 ydm_all_in_one.launch 中增加地图尺寸
rosparam set /dynprob_grid_mapper/global_width 120.0   # 从默认值增加到120m
rosparam set /dynprob_grid_mapper/global_height 120.0
```

#### 方案5: 启用调试日志
```cpp
// 在 ThetaStarPlan 函数中添加调试输出
ROS_INFO("[YdmThetaStar] Planning from (%.2f, %.2f) to (%.2f, %.2f)",
         start.x, start.y, goal.x, goal.y);
ROS_INFO("[YdmThetaStar] Path found: %zu waypoints", path_world.size());
ROS_INFO("[YdmThetaStar] Path length: %.2f, unk_ratio: %.2f, max_unk_run: %.2f",
         path_length, unk_ratio, max_unk_run);
```

### 5. 诊断命令

```bash
# 检查规划器是否收到costmap
rostopic echo /ydm/global_costmap_inflated -n 1 | head -20

# 检查规划器是否生成路径
rostopic echo /ydm/global_plan -n 1

# 查看规划器日志
rosnode info /move_base_flex | grep -A 5 "Publications"

# 检查目标点是否在地图范围内
rostopic echo /move_base_flex/goal -n 1

# 可视化costmap
# 在RViz中添加 Map -> /ydm/global_costmap_inflated
```

### 6. 代码改进建议

#### 改进1: 添加更多ROS参数支持
```cpp
// 在 initialize() 函数中添加:
pnh.param<double>("lambda_dyn", lambda_dyn_, 20.0);  // 降低默认值
pnh.param<int>("free_th", free_th_, 25);
pnh.param<int>("lethal_th", lethal_th_, 100);
pnh.param<bool>("verbose", verbose_, false);
```

#### 改进2: 添加详细日志
```cpp
if (verbose_) {
    ROS_INFO("[YdmThetaStar] Planning: start=(%.2f,%.2f) goal=(%.2f,%.2f)",
             start.x, start.y, goal.x, goal.y);
    ROS_INFO("[YdmThetaStar] Costmap: %dx%d, resolution=%.2f",
             meta.width, meta.height, meta.resolution);
}
```

#### 改进3: 放宽约束或使其可配置
```cpp
// 将硬编码的约束检查改为可选
pnh.param<bool>("enforce_unknown_constraints", enforce_unknown_constraints_, true);

if (enforce_unknown_constraints_) {
    if (unk_ratio > unknown_ratio_max_) {
        ROS_WARN("[YdmThetaStar] Path rejected: unk_ratio %.2f > %.2f",
                 unk_ratio, unknown_ratio_max_);
        return false;
    }
}
```

### 7. 总结

**最可能的问题**:
1. 未知空间约束过严，导致无法规划到远处目标
2. 动态惩罚系数过高，过度避开动态区域
3. Costmap数据质量问题（需要在RViz中可视化确认）

**推荐操作顺序**:
1. 在RViz中可视化 `/ydm/global_costmap_inflated` 确认地图质量
2. 尝试方案1（放宽未知空间约束）
3. 如果仍然失败，添加调试日志查看具体失败原因
4. 根据日志调整其他参数

**需要用户提供的信息**:
- 规划失败时的具体错误信息
- 目标点的位置（是否在地图范围内）
- RViz中costmap的可视化截图
- 规划器的日志输出
