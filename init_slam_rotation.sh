#!/usr/bin/env bash
# 快速初始化SLAM - 360度旋转

echo "🔄 开始360度旋转初始化SLAM..."

# 开始旋转
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
    "linear: {x: 0.0, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.4}" &

PID=$!

# 旋转16秒 (0.4 rad/s * 16s ≈ 360°)
sleep 16

# 停止
kill $PID 2>/dev/null
rostopic pub -1 /cmd_vel geometry_msgs/Twist \
    "linear: {x: 0.0, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.0}"

echo "✅ 初始化完成！"
echo "   现在应该可以看到前沿点了"
