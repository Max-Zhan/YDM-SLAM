# 性能优化和计时系统

## 🚀 新增功能

### 1. 详细性能计时系统

每隔N帧（默认10帧）输出详细的性能统计，包括：
- **YOLO检测**：异步执行时间
- **ORB提取**：特征点提取时间
- **FlowNet**：光流计算时间（可选异步）
- **Verify**：动态对象验证和剔除时间（OpenMP并行化）
- **Pose**：位姿估计时间
- **Track**：局部地图跟踪时间
- **Total**：总帧处理时间

### 2. FlowNet异步执行（实验性）

FlowNet计算可以与其他操作并行执行，进一步提升性能。

### 3. VerifyAndPruneFeatures OpenMP并行化

使用多核CPU并行处理动态对象验证，提升处理速度。

## 📊 使用方法

### 环境变量配置

```bash
# 启用性能计时（推荐）
export YDM_PERF_TIMING=1              # 1=启用，0=禁用
export YDM_PERF_TIMING_WINDOW=10      # 每N帧输出一次统计

# FlowNet异步执行（实验性，默认关闭）
export YDM_FLOWNET_ASYNC=0            # 0=同步，1=异步

# 运行SLAM
./run_dynamic.sh
```

### 使用测试脚本

```bash
# 使用预配置的性能测试
./test_performance.sh
```

## 📈 输出示例

```
[PERF] Frame 10-19 (10 frames avg):
  Total:   45.2ms (22.1 FPS)
  ├─ YOLO:      15.3ms (33.8%)
  ├─ ORB:       12.1ms (26.8%)
  ├─ FlowNet:    8.7ms (19.2%)
  ├─ Verify:     3.2ms ( 7.1%)
  ├─ Pose:       2.8ms ( 6.2%)
  └─ Track:      3.1ms ( 6.9%)
```

## 🔧 性能优化建议

### 已实现的优化：
- ✅ YOLO异步执行（std::async）
- ✅ VerifyAndPruneFeatures OpenMP并行化
- ✅ LocalMapping后台线程
- ✅ PointCloudMapping独立线程
- ✅ Viewer独立线程

### 可选优化：
- ⚙️ FlowNet异步执行（YDM_FLOWNET_ASYNC=1）
- ⚙️ 调整YDM_PERF_TIMING_WINDOW适应您的需求

## 🐛 故障排除

### 计时统计不显示

确保启用了计时系统：
```bash
export YDM_PERF_TIMING=1
```

### FlowNet异步导致错误

如果遇到问题，关闭异步模式：
```bash
export YDM_FLOWNET_ASYNC=0
```

### 性能下降

1. 检查是否启用了不必要的调试输出
2. 确保YDM_PIPELINE_PROFILE=0（避免重复统计）
3. 调整YDM_PERF_TIMING_WINDOW减少输出频率

## 📝 技术细节

### 计时精度
使用`std::chrono::high_resolution_clock`，精度约1微秒。

### 线程安全
所有计时变量使用局部存储，无需额外同步。

### 性能开销
计时系统开销 < 0.1ms/帧（可忽略）。

## 🎯 典型性能指标（RTX 5060 Ti）

- **YOLO (yolo11s-seg)**: 14-17ms
- **FastFlowNet**: 8-12ms
- **ORB提取 (1000 features)**: 10-15ms
- **VerifyAndPruneFeatures**: 0.4-0.8ms
- **总帧时间**: 40-50ms (20-25 FPS)

## 🔗 相关文件

- `src/Tracking.cc`: 核心计时逻辑
- `include/Tracking.h`: 性能统计数据结构
- `run_dynamic.sh`: 配置脚本
- `test_performance.sh`: 测试脚本
