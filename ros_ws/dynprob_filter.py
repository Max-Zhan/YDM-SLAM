#!/usr/bin/env python3
"""
YDM-SLAM Dynamic Probability Filter
根据点云 alpha 通道（动态概率）过滤点云，用于 OctoMap/Costmap 集成

Alpha 编码规则：
  alpha = 255 * (1 - p_dyn)
  - alpha = 0   → p_dyn = 1.0 (完全动态)
  - alpha = 255 → p_dyn = 0.0 (完全静态)

用法:
  rosrun ydm_slam_ros dynprob_filter.py
  
环境变量配置:
  YDM_DYNPROB_FILTER_ALPHA_MIN=178  # 对应 p_dyn < 0.3
"""

import rospy
import struct
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2
import std_msgs.msg

class DynProbFilter:
    def __init__(self):
        # 读取环境变量配置
        self.alpha_min = rospy.get_param('~alpha_min', 178)  # 默认过滤 p_dyn > 0.3
        self.input_topic = rospy.get_param('~input_topic', '/ydm/static_cloud_cam')
        self.output_topic = rospy.get_param('~output_topic', '/ydm/static_filtered')
        
        # 统计计数器
        self.total_points = 0
        self.filtered_points = 0
        self.msg_count = 0
        
        # Publisher & Subscriber
        self.pub = rospy.Publisher(self.output_topic, PointCloud2, queue_size=1)
        self.sub = rospy.Subscriber(self.input_topic, PointCloud2, self.callback, queue_size=1)
        
        # 定时打印统计信息
        self.timer = rospy.Timer(rospy.Duration(5.0), self.print_stats)
        
        rospy.loginfo(f"[DynProbFilter] Started")
        rospy.loginfo(f"  Input:  {self.input_topic}")
        rospy.loginfo(f"  Output: {self.output_topic}")
        rospy.loginfo(f"  Alpha threshold: {self.alpha_min} (p_dyn < {1.0 - self.alpha_min/255.0:.2f})")
        
    def callback(self, msg):
        """处理输入点云，根据 alpha 通道过滤"""
        points_filtered = []
        count_input = 0
        count_output = 0
        
        # 遍历点云
        for data in pc2.read_points(msg, skip_nans=True):
            count_input += 1
            x, y, z = data[0], data[1], data[2]
            
            # 提取 RGB + Alpha
            rgb = data[3]
            
            # 假设点云格式为 XYZRGBA，需要解包
            # PointCloud2 的 rgb 字段通常编码为 float32，内部是 uint32
            rgb_int = struct.unpack('I', struct.pack('f', rgb))[0]
            
            # 提取 alpha 通道（最高8位）
            a = (rgb_int >> 24) & 0xFF
            
            # 过滤：只保留高静态概率的点
            if a >= self.alpha_min:
                points_filtered.append([x, y, z, rgb])
                count_output += 1
        
        # 更新统计
        self.total_points += count_input
        self.filtered_points += count_output
        self.msg_count += 1
        
        # 发布过滤后的点云
        if points_filtered:
            header = std_msgs.msg.Header()
            header.stamp = msg.header.stamp
            header.frame_id = msg.header.frame_id
            
            # 创建输出点云（保持原始字段格式）
            fields = [
                PointField('x', 0, PointField.FLOAT32, 1),
                PointField('y', 4, PointField.FLOAT32, 1),
                PointField('z', 8, PointField.FLOAT32, 1),
                PointField('rgb', 12, PointField.FLOAT32, 1),
            ]
            
            filtered_msg = pc2.create_cloud(header, fields, points_filtered)
            self.pub.publish(filtered_msg)
    
    def print_stats(self, event):
        """定时打印统计信息"""
        if self.msg_count == 0:
            rospy.loginfo("[DynProbFilter] No messages received yet")
            return
        
        avg_input = self.total_points / self.msg_count
        avg_output = self.filtered_points / self.msg_count
        retention_rate = (avg_output / avg_input * 100) if avg_input > 0 else 0
        
        rospy.loginfo(f"[DynProbFilter] Stats (last {self.msg_count} msgs):")
        rospy.loginfo(f"  Avg input:  {avg_input:.0f} points/frame")
        rospy.loginfo(f"  Avg output: {avg_output:.0f} points/frame")
        rospy.loginfo(f"  Retention:  {retention_rate:.1f}%")
        
        # 重置计数器
        self.total_points = 0
        self.filtered_points = 0
        self.msg_count = 0

def main():
    rospy.init_node('dynprob_filter', anonymous=False)
    
    try:
        filter_node = DynProbFilter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
