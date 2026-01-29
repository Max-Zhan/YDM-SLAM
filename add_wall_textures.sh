#!/usr/bin/env bash
# 给墙壁添加高对比度纹理以改善特征检测

set -euo pipefail

MODELS_DIR="/home/max/DynamicSLAM/YOLOv8-ORBSLAM/ros_ws/src/aws-robomaker-small-house-world/models"

echo "=== 给墙壁添加纹理图案 ==="
echo ""

# 方案1: 修改墙壁SDF，添加材质
echo "📝 方案1: 修改墙壁材质（添加Gazebo材质）"
echo ""

for wall_model in "aws_robomaker_residential_HouseWallB_01" "aws_robomaker_residential_RoomWall_01"; do
    SDF_FILE="$MODELS_DIR/$wall_model/model.sdf"
    BACKUP_FILE="${SDF_FILE}.backup"

    if [ -f "$SDF_FILE" ]; then
        echo "处理: $wall_model"

        # 备份
        cp "$SDF_FILE" "$BACKUP_FILE"

        # 检查是否已经有material标签
        if grep -q "<material>" "$SDF_FILE"; then
            echo "  ⚠️  已有材质定义，跳过"
        else
            # 在visual标签中添加材质
            sed -i '/<visual name="visual">/a\
        <material>\
          <script>\
            <uri>file://media/materials/scripts/gazebo.material</uri>\
            <name>Gazebo/WoodPallet</name>\
          </script>\
        </material>' "$SDF_FILE"
            echo "  ✅ 已添加木纹材质"
        fi
    fi
done

echo ""
echo "=== 可用的Gazebo材质 ==="
echo ""
echo "高对比度纹理（推荐用于SLAM）:"
echo "  • Gazebo/WoodPallet - 木板纹理（高对比度）"
echo "  • Gazebo/CeilingTiled - 瓷砖纹理"
echo "  • Gazebo/Bricks - 砖墙纹理"
echo "  • Gazebo/WoodFloor - 木地板纹理"
echo ""
echo "如需更改材质，编辑SDF文件中的<name>标签"
echo ""
echo "恢复原始文件:"
echo "  cp $MODELS_DIR/aws_robomaker_residential_HouseWallB_01/model.sdf.backup \\"
echo "     $MODELS_DIR/aws_robomaker_residential_HouseWallB_01/model.sdf"
