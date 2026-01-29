# YDM-SLAM 配置管理指南

## 问题

原始的 `run_gazebo_turtlebot.sh` 包含75个 `YDM_*` 环境变量，配置分散且难以管理。

## 解决方案

采用**配置文件 + 加载脚本**的方式，将配置集中管理。

## 新的配置结构

```
YOLOv8-ORBSLAM/
├── config/
│   ├── ydm_slam_gazebo.yaml      # Gazebo仿真配置
│   ├── ydm_slam_real_robot.yaml  # 真实机器人配置 (待创建)
│   ├── ydm_slam_debug.yaml       # 调试配置 (待创建)
│   └── load_ydm_config.sh        # 配置加载脚本
├── run_gazebo_simple.sh          # 简化的启动脚本
└── run_gazebo_turtlebot.sh       # 原始脚本 (保留)
```

## 使用方法

### 方法1: 使用简化脚本 (推荐)

```bash
# 使用默认配置 (config/ydm_slam_gazebo.yaml)
./run_gazebo_simple.sh

# 覆盖特定参数
USE_TEB=0 ./run_gazebo_simple.sh  # 使用TrajectoryPlanner而不是TEB
```

### 方法2: 手动加载配置

```bash
# 加载配置
source config/load_ydm_config.sh gazebo

# 查看已加载的配置
env | grep YDM_ | sort

# 运行SLAM
./Examples/ROS/rgbd_ros Vocabulary/ORBvoc.txt Examples/RGB-D/RealSense_D435i.yaml
```

### 方法3: 使用原始脚本 (向后兼容)

```bash
# 原始脚本仍然可用
./run_gazebo_turtlebot.sh
```

## 配置文件格式

配置文件使用YAML格式，按功能模块组织：

```yaml
# config/ydm_slam_gazebo.yaml

slam:
  vocab_path: "Vocabulary/ORBvoc.txt"
  rgb_topic: "/realsense_gazebo_plugin/camera/color/image_raw"

yolo:
  model_path: "models/yolo11s-seg.onnx"
  conf_threshold: 0.5

dynamic_prob:
  tau_drop: 0.55
  cull_mode: "soft"

ros:
  enabled: true
  transform_mode: "CAMERA_OPTICAL"

depth:
  min_depth: 0.1
  max_depth: 4.8
```

## 配置加载机制

`load_ydm_config.sh` 脚本会：

1. 读取YAML配置文件
2. 将配置转换为 `YDM_*` 环境变量
3. 处理路径（相对→绝对）
4. 转换布尔值（true/false → 1/0）

**示例转换**:
```yaml
dynamic_prob:
  tau_drop: 0.55
```
↓
```bash
export YDM_DYNAMIC_PROB_TAU_DROP=0.55
```

## 创建新配置

### 1. 复制现有配置

```bash
cp config/ydm_slam_gazebo.yaml config/ydm_slam_my_config.yaml
```

### 2. 编辑配置

```bash
vim config/ydm_slam_my_config.yaml
```

### 3. 使用新配置

```bash
source config/load_ydm_config.sh my_config
```

## 常见配置场景

### 场景1: 调试模式

创建 `config/ydm_slam_debug.yaml`:

```yaml
visualization:
  view_debug: true
  view_debug_every: 1

performance:
  timing: true
  verbose: true
  debug_dynamic: true

dynamic_prob:
  log: true
  log_path: "/tmp/ydm_dynprob.log"
```

使用:
```bash
source config/load_ydm_config.sh debug
```

### 场景2: 真实机器人

创建 `config/ydm_slam_real_robot.yaml`:

```yaml
slam:
  rgb_topic: "/camera/color/image_raw"
  depth_topic: "/camera/aligned_depth_to_color/image_raw"

depth:
  min_depth: 0.3  # 真实相机可能需要更大的最小深度
  max_depth: 3.0

ros:
  publish_tf: true  # 真实机器人需要SLAM发布TF
  camera_frame: "camera_color_optical_frame"
```

### 场景3: 高性能模式

创建 `config/ydm_slam_performance.yaml`:

```yaml
dynamic_prob:
  obs_stride: 5  # 降低检测频率

visualization:
  view_debug: false  # 禁用可视化

performance:
  timing: false
  verbose: false
```

## 参数覆盖优先级

1. **命令行环境变量** (最高优先级)
   ```bash
   YDM_DYNAMIC_PROB_TAU_DROP=0.7 ./run_gazebo_simple.sh
   ```

2. **配置文件**
   ```yaml
   dynamic_prob:
     tau_drop: 0.55
   ```

3. **代码默认值** (最低优先级)
   ```cpp
   tau_drop_ = 0.55;
   ```

## 配置验证

检查已加载的配置:

```bash
# 加载配置
source config/load_ydm_config.sh gazebo

# 查看所有YDM变量
env | grep YDM_ | sort

# 查看特定变量
echo $YDM_DYNAMIC_PROB_TAU_DROP
echo $YDM_YOLO_MODEL_PATH
```

## 迁移指南

### 从旧脚本迁移

如果您有自定义的环境变量设置:

**旧方式** (run_gazebo_turtlebot.sh):
```bash
export YDM_DYNPROB_TAU_DROP=0.60
export YDM_YOLO_CONF_TH=0.6
export YDM_PCD_MIN_DEPTH=0.2
```

**新方式** (config/ydm_slam_custom.yaml):
```yaml
dynamic_prob:
  tau_drop: 0.60

yolo:
  conf_threshold: 0.6

depth:
  min_depth: 0.2
```

然后:
```bash
source config/load_ydm_config.sh custom
```

## 优势

### ✅ 集中管理
- 所有配置在一个YAML文件中
- 按功能模块组织，易于查找

### ✅ 可读性强
- YAML格式比shell脚本更清晰
- 支持注释和文档

### ✅ 可复用
- 创建多个配置文件用于不同场景
- 配置文件可以版本控制

### ✅ 向后兼容
- 原始脚本仍然可用
- 环境变量仍然可以覆盖

### ✅ 易于维护
- 修改配置不需要编辑复杂的shell脚本
- 减少配置错误

## 注意事项

1. **YAML解析限制**: 当前的 `load_ydm_config.sh` 使用简单的sed/awk解析，不支持复杂的YAML特性（如列表、多行字符串）

2. **路径处理**: 相对路径会自动转换为绝对路径，基于项目根目录

3. **布尔值**: YAML中的 `true/false` 会自动转换为 `1/0`

4. **命名约定**: YAML中的嵌套结构会转换为下划线分隔的大写变量名
   ```yaml
   dynamic_prob:
     tau_drop: 0.55
   ```
   →
   ```bash
   YDM_DYNAMIC_PROB_TAU_DROP=0.55
   ```

## 故障排除

### 问题: 配置没有生效

**检查**:
```bash
# 确认配置已加载
env | grep YDM_DYNAMIC_PROB_TAU_DROP

# 检查配置文件语法
cat config/ydm_slam_gazebo.yaml | grep tau_drop
```

### 问题: 找不到配置文件

**解决**:
```bash
# 检查文件是否存在
ls -l config/ydm_slam_*.yaml

# 使用绝对路径
source /home/max/DynamicSLAM/YOLOv8-ORBSLAM/config/load_ydm_config.sh gazebo
```

### 问题: 变量名不匹配

**检查变量名转换**:
```bash
# YAML: dynamic_prob.tau_drop
# 变量: YDM_DYNAMIC_PROB_TAU_DROP

# 验证
source config/load_ydm_config.sh gazebo
env | grep TAU_DROP
```

## 下一步

1. **创建更多配置文件**: 为不同场景创建专用配置
2. **改进YAML解析**: 考虑使用 `yq` 或 Python 脚本进行更强大的YAML解析
3. **配置验证**: 添加配置文件语法和值的验证
4. **配置模板**: 创建配置模板和示例
5. **文档生成**: 从配置文件自动生成文档
