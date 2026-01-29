#!/usr/bin/env bash
# 给Small House墙壁添加视觉特征（海报、图片等）以改善SLAM

set -euo pipefail

WORLD_FILE="/home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/src/aws-robomaker-small-house-world/worlds/small_house.world"
BACKUP_FILE="${WORLD_FILE}.backup_$(date +%Y%m%d_%H%M%S)"

echo "=== 给Small House添加墙壁装饰 ==="
echo ""

# 备份原始world文件
echo "📋 备份原始world文件..."
cp "$WORLD_FILE" "$BACKUP_FILE"
echo "✅ 备份到: $BACKUP_FILE"
echo ""

# 添加墙壁装饰（海报、画框等）
echo "🎨 添加墙壁装饰..."

# 在world文件中添加多个Portrait（画框）模型
# 这些模型已经存在于Small House中，我们只需要添加更多实例

cat >> "$WORLD_FILE" << 'EOF'

    <!-- Additional Wall Decorations for Visual Features -->

    <!-- Living Room Wall Portraits -->
    <model name='PortraitA_Extra_01'>
      <pose>-1.5 3.0 1.5 0 0 1.57</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_PortraitA_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

    <model name='PortraitB_Extra_01'>
      <pose>2.0 -3.5 1.5 0 0 0</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_PortraitB_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

    <model name='PortraitC_Extra_01'>
      <pose>-3.0 0.0 1.5 0 0 -1.57</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_PortraitC_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

    <!-- Hallway Decorations -->
    <model name='PortraitD_Extra_01'>
      <pose>0.0 2.0 1.5 0 0 3.14</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_PortraitD_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

    <model name='PortraitE_Extra_01'>
      <pose>1.5 1.0 1.5 0 0 0</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_PortraitE_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

    <!-- Kitchen Wall Decorations -->
    <model name='Board_Extra_01'>
      <pose>-2.0 -2.0 1.3 0 0 1.57</pose>
      <static>1</static>
      <link name='link'>
        <visual name='visual'>
          <geometry>
            <mesh>
              <uri>model://aws_robomaker_residential_Board_01</uri>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>

EOF

echo "✅ 已添加6个墙壁装饰"
echo ""

echo "=== 完成 ==="
echo ""
echo "已添加的装饰:"
echo "  • 客厅: 3个画框"
echo "  • 走廊: 2个画框"
echo "  • 厨房: 1个装饰板"
echo ""
echo "这些装饰提供了丰富的视觉特征，帮助ORB-SLAM提取特征点"
echo ""
echo "如需恢复原始world:"
echo "  cp $BACKUP_FILE $WORLD_FILE"
