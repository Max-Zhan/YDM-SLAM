#pragma once

#ifdef YDM_WITH_ROS

#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Empty.h>
#include <tf2_ros/transform_broadcaster.h>

// Avoid OpenCV cvflann macro leaking into PCL/flann headers
#ifdef FLANN_NAMESPACE
#undef FLANN_NAMESPACE
#endif
#define FLANN_NAMESPACE flann
#include <flann/defines.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <sophus/se3.hpp>
#include <Eigen/Core>

namespace ORB_SLAM3 {

class RosBridge {
public:
    static RosBridge& Instance();

    // Safe to call even if ros::init() was not called; it will no-op.
    bool IsReady() const;

    // Publish camera-frame point clouds for clearing (no axis/world transform).
    void PublishCameraCloud(
        const pcl::PointCloud<pcl::PointXYZRGBA>& static_cam_orb,
        const pcl::PointCloud<pcl::PointXYZRGBA>* static_semantic_cam_orb,
        const pcl::PointCloud<pcl::PointXYZRGBA>* dynamic_cam_orb,
        const pcl::PointCloud<pcl::PointXYZRGBA>* free_space_cam_orb,
        const Sophus::SE3f& Twc_orb,
        double timestamp_sec);

    // Optional: publish map-frame clouds for RViz (ORB world -> ROS map axes).
    void PublishMapCloud(
        const pcl::PointCloud<pcl::PointXYZRGBA>& static_map_orb,
        const pcl::PointCloud<pcl::PointXYZRGBA>* dynamic_map_orb,
        double timestamp_sec);

    void PublishMapReset();

    // Publish camera pose TF (map->odom or map->camera).
    // This allows System.cc to publish TF on every tracked frame (30Hz)
    // instead of waiting for KeyFrames (low frequency).
    void PublishPose(const Sophus::SE3f& Twc_orb, double timestamp_sec);

private:
    RosBridge();

    void EnsureInit();
    void PublishTF(const Sophus::SE3f& Twc_orb, const ros::Time& stamp);
    void StartTfKeepalive();
    void TfKeepaliveLoop(double rate_hz);
    void StartMapKeepalive();
    void MapKeepaliveLoop(double rate_hz);

    // ORB(optical-like) -> ROS(map ENU-like): [x y z] -> [z, -x, -y]
    static Eigen::Matrix3f R_orb_to_ros();

    // Helper: Encode dynamic probability into intensity field for OctoMap/Costmap
    // intensity = 100 * (1 - p_dyn), so static points have high intensity
    static void EncodeDynProbToIntensity(pcl::PointCloud<pcl::PointXYZRGBA>& cloud);

private:
    bool initialized_ = false;
    std::unique_ptr<ros::NodeHandle> nh_;

    ros::Publisher pub_static_;
    ros::Publisher pub_static_semantic_;
    ros::Publisher pub_dynamic_;
    ros::Publisher pub_free_space_;
    ros::Publisher pub_static_map_;
    ros::Publisher pub_dynamic_map_;
    ros::Publisher pub_pose_;
    ros::Publisher pub_odom_;
    ros::Publisher pub_map_reset_;

    tf2_ros::TransformBroadcaster tf_br_;

    std::string frame_id_map_;
    std::string frame_id_camera_;
    std::string frame_id_base_link_;

    std::atomic<bool> tf_keepalive_running_{false};
    std::thread tf_keepalive_thread_;
    std::mutex tf_keepalive_mutex_;
    Sophus::SE3f last_twc_orb_ = Sophus::SE3f();
    ros::Time last_stamp_;
    bool has_last_twc_ = false;

    std::atomic<bool> map_keepalive_running_{false};
    std::thread map_keepalive_thread_;
    std::mutex map_keepalive_mutex_;
    sensor_msgs::PointCloud2 last_static_map_msg_;
    bool has_last_static_map_ = false;
};

} // namespace ORB_SLAM3

#endif // YDM_WITH_ROS
