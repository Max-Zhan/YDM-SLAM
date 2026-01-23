#!/usr/bin/env python3
"""
验证YDM-SLAM点云中的动态概率编码
检查alpha通道是否正确存储 w_static = (1 - p_dyn)
"""

import rospy
import struct
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

def verify_alpha_encoding(msg):
    """分析点云的alpha通道分布"""
    
    alpha_values = []
    
    for data in pc2.read_points(msg, skip_nans=True):
        rgb = data[3]
        rgb_int = struct.unpack('I', struct.pack('f', rgb))[0]
        a = (rgb_int >> 24) & 0xFF
        alpha_values.append(a)
    
    if not alpha_values:
        rospy.logwarn("点云为空")
        return
    
    # 统计分析
    alpha_min = min(alpha_values)
    alpha_max = max(alpha_values)
    alpha_avg = sum(alpha_values) / len(alpha_values)
    
    # 计算对应的动态概率
    p_dyn_min = 1.0 - alpha_max / 255.0
    p_dyn_max = 1.0 - alpha_min / 255.0
    p_dyn_avg = 1.0 - alpha_avg / 255.0
    
    # 统计各个区间
    bins = {
        "完全静态(p<0.1)": 0,
        "偏静态(0.1≤p<0.3)": 0,
        "不确定(0.3≤p<0.7)": 0,
        "偏动态(0.7≤p<0.9)": 0,
        "完全动态(p≥0.9)": 0
    }
    
    for a in alpha_values:
        p = 1.0 - a / 255.0
        if p < 0.1:
            bins["完全静态(p<0.1)"] += 1
        elif p < 0.3:
            bins["偏静态(0.1≤p<0.3)"] += 1
        elif p < 0.7:
            bins["不确定(0.3≤p<0.7)"] += 1
        elif p < 0.9:
            bins["偏动态(0.7≤p<0.9)"] += 1
        else:
            bins["完全动态(p≥0.9)"] += 1
    
    # 输出报告
    rospy.loginfo("=" * 50)
    rospy.loginfo("YDM-SLAM 动态概率编码验证报告")
    rospy.loginfo("=" * 50)
    rospy.loginfo(f"总点数: {len(alpha_values)}")
    rospy.loginfo("")
    rospy.loginfo(f"Alpha 通道范围: [{alpha_min}, {alpha_max}]")
    rospy.loginfo(f"Alpha 平均值:   {alpha_avg:.1f}")
    rospy.loginfo("")
    rospy.loginfo(f"动态概率范围: [{p_dyn_min:.3f}, {p_dyn_max:.3f}]")
    rospy.loginfo(f"动态概率平均: {p_dyn_avg:.3f}")
    rospy.loginfo("")
    rospy.loginfo("动态概率分布:")
    for label, count in bins.items():
        percent = count / len(alpha_values) * 100
        rospy.loginfo(f"  {label}: {count:6d} 点 ({percent:5.1f}%)")
    rospy.loginfo("")
    
    # 验证结果
    if alpha_max == 255 and alpha_min == 0:
        rospy.loginfo("✅ Alpha通道使用完整范围 [0, 255]")
    elif alpha_max < 200:
        rospy.logwarn("⚠️  Alpha通道最大值偏低，可能存在编码问题")
    
    if bins["完全静态(p<0.1)"] > len(alpha_values) * 0.5:
        rospy.loginfo("✅ 大部分点为静态（符合预期）")
    elif bins["完全动态(p≥0.9)"] > len(alpha_values) * 0.3:
        rospy.logwarn("⚠️  动态点比例过高，检查YDM_DYNPROB_TAU_DROP参数")
    
    rospy.loginfo("=" * 50)

def main():
    rospy.init_node('verify_dynprob_encoding', anonymous=False)
    
    topic = rospy.get_param('~topic', '/ydm/static_cloud_cam')
    
    rospy.loginfo(f"等待点云话题: {topic}")
    rospy.loginfo("收到第一帧后将输出分析报告...")
    rospy.loginfo("按 Ctrl+C 停止")
    
    try:
        msg = rospy.wait_for_message(topic, PointCloud2, timeout=30.0)
        verify_alpha_encoding(msg)
        
        # 可选：持续监控
        rate = rospy.Rate(0.2)  # 每5秒分析一次
        rospy.Subscriber(topic, PointCloud2, verify_alpha_encoding, queue_size=1)
        rospy.spin()
        
    except rospy.ROSException:
        rospy.logerr(f"超时: 未收到 {topic} 话题")
        rospy.logerr("请确认:")
        rospy.logerr("  1. YDM-SLAM 已启动")
        rospy.logerr("  2. 设置了 YDM_ROS=1")
        rospy.logerr("  3. 话题名称正确")

if __name__ == '__main__':
    main()
