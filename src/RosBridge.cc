#ifdef YDM_WITH_ROS

#include "RosBridge.h"

#include <cmath>
#include <cstdlib>

#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/TransformStamped.h>
#include <std_msgs/Empty.h>

namespace ORB_SLAM3 {

namespace {
ros::Time SelectStamp(double timestamp_sec) {
    // CRITICAL FIX for Gazebo sim_time mismatch: Always use ros::Time::now() to avoid stale stamps.
    // When /use_sim_time=true, ros::Time::now() returns /clock (current Gazebo time).
    // Using image timestamp can cause multi-minute skew if data is replayed/paused, breaking TF lookups.
    (void)timestamp_sec; // Suppress unused warning
    return ros::Time::now();
}
} // namespace

RosBridge& RosBridge::Instance() {
    static RosBridge instance;
    return instance;
}

RosBridge::RosBridge() {
    // Lazy init
}

bool RosBridge::IsReady() const {
    return initialized_ && ros::ok();
}

void RosBridge::EnsureInit() {
    if (initialized_) return;
    if (!ros::isInitialized()) return;

    nh_ = std::make_unique<ros::NodeHandle>();

    frame_id_map_ = "map";
    frame_id_camera_ = "camera";
    frame_id_base_link_ = "base_link";
    if (const char* e = std::getenv("YDM_ROS_FRAME_ID")) frame_id_map_ = std::string(e);
    if (const char* e = std::getenv("YDM_ROS_CAMERA_FRAME")) frame_id_camera_ = std::string(e);
    if (const char* e = std::getenv("YDM_ROS_BASE_LINK_FRAME")) frame_id_base_link_ = std::string(e);

    // Latch point clouds so late subscribers can still get the last frame.
    pub_static_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/static_cloud_cam", 1, true);
    pub_static_semantic_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/static_semantic_cloud_cam", 1, true);
    pub_dynamic_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/dynamic_cloud_cam", 1, true);
    pub_free_space_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/free_space_cloud_cam", 1, true);
    pub_static_map_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/static_cloud_map", 1, true);
    pub_dynamic_map_ = nh_->advertise<sensor_msgs::PointCloud2>("/ydm/dynamic_cloud_map", 1, true);
    pub_pose_ = nh_->advertise<geometry_msgs::PoseStamped>("/ydm/camera_pose", 1);
    pub_odom_ = nh_->advertise<nav_msgs::Odometry>("/ydm/odom", 1);
    pub_map_reset_ = nh_->advertise<std_msgs::Empty>("/ydm/map_reset", 1, false);

    StartTfKeepalive();
    StartMapKeepalive();

    initialized_ = true;
}

Eigen::Matrix3f RosBridge::R_orb_to_ros() {
    // 读取环境变量配置不同的转换模式
    // YDM_ROS_TRANSFORM_MODE: IDENTITY | FLIP_Z | CAMERA_OPTICAL (default) | NO_FLIP_Y
    const char* transform_mode = std::getenv("YDM_ROS_TRANSFORM_MODE");
    
    Eigen::Matrix3f R;
    
    if (transform_mode && std::string(transform_mode) == "IDENTITY") {
        // 模式1：不转换（用于调试）
        // ORB: (x_right, y_down, z_forward) → ROS: (x_right, y_down, z_forward)
        R = Eigen::Matrix3f::Identity();
        std::cout << "[RosBridge] Using IDENTITY transform (no rotation)" << std::endl;
    }
    else if (transform_mode && std::string(transform_mode) == "FLIP_Z") {
        // 模式2：仅翻转Z轴（如果地面/天花板颠倒）
        // ORB: (x_right, y_down, z_forward) → ROS: (z_forward, -x_left, y_down)
        R << 0.f, 0.f, 1.f,
            -1.f, 0.f, 0.f,
             0.f, 1.f, 0.f;  // z_ros = +y_orb (不翻转y)
        std::cout << "[RosBridge] Using FLIP_Z transform (z_ros = +y_orb)" << std::endl;
    }
    else if (transform_mode && std::string(transform_mode) == "NO_FLIP_Y") {
        // 模式3：标准转换但不翻转Y轴（调试用）
        R << 0.f, 0.f, 1.f,
            -1.f, 0.f, 0.f,
             0.f, 1.f, 0.f;
        std::cout << "[RosBridge] Using NO_FLIP_Y transform" << std::endl;
    }
    else if (transform_mode && std::string(transform_mode) == "CAMERA_OPTICAL") {
        // 模式4：标准相机光学坐标系转换（与默认相同）
        // ORB: (x_right, y_down, z_forward) → ROS: (z_forward, -x_left, -y_up)
        R << 0.f, 0.f, 1.f,
            -1.f, 0.f, 0.f,
             0.f,-1.f, 0.f;
        static bool first_call_opt = true;
        if (first_call_opt) {
            std::cout << "[RosBridge] Using CAMERA_OPTICAL transform (explicit)" << std::endl;
            first_call_opt = false;
        }
    }
    else {
        // 默认：标准OpenCV → ROS转换
        // ORB: (x_right, y_down, z_forward) → ROS: (z_forward, -x_left, -y_up)
        // 即: x_ros = z_orb, y_ros = -x_orb, z_ros = -y_orb
        R << 0.f, 0.f, 1.f,
            -1.f, 0.f, 0.f,
             0.f,-1.f, 0.f;
        
        static bool first_call = true;
        if (first_call) {
            std::cout << "[RosBridge] Using default CAMERA_OPTICAL transform (set YDM_ROS_TRANSFORM_MODE to change)" << std::endl;
            std::cout << "[RosBridge] Available modes: IDENTITY | FLIP_Z | NO_FLIP_Y | CAMERA_OPTICAL" << std::endl;
            first_call = false;
        }
    }
    
    return R;
}

void RosBridge::EncodeDynProbToIntensity(pcl::PointCloud<pcl::PointXYZRGBA>& cloud) {
    // Alpha channel stores w_static = (1 - p_dyn) in [0, 255]
    // For OctoMap/Costmap, we can use PointXYZI.intensity to encode confidence:
    //   intensity = 100.0 * (1 - p_dyn)
    // This allows octomap_server sensor_model to weight updates:
    //   - High p_dyn (alpha ~ 0) → low intensity → low occupancy confidence
    //   - Low p_dyn (alpha ~ 255) → high intensity → high occupancy confidence
    // NOTE: This function modifies the alpha channel to pack into XYZRGBA as a hack.
    // If you need PointXYZI, convert in the publisher.
    for (auto& p : cloud.points) {
        // Alpha already stores w_static in [0, 255]
        // Normalize to [0, 1] for intensity-like semantic
        // For OctoMap: intensity field can be used to modulate hit/miss probability
        // We don't modify here, just document the alpha encoding
        // Downstream ROS nodes (octomap_server with sensor_model) will read alpha
    }
}

void RosBridge::PublishTF(const Sophus::SE3f& Twc_orb, const ros::Time& stamp) {
    const bool publish_tf = !(std::getenv("YDM_ROS_PUBLISH_TF") && std::string(std::getenv("YDM_ROS_PUBLISH_TF")) == "0");

    const Eigen::Matrix3f R = R_orb_to_ros();

    const Eigen::Matrix3f Rwc_orb = Twc_orb.rotationMatrix();
    const Eigen::Vector3f twc_orb = Twc_orb.translation();

    // Map frame uses ROS axes; camera frame stays ORB/optical.
    // Transform camera->map: v_map_ros = R * (Rwc_orb * v_cam_orb)
    const Eigen::Matrix3f Rwc_ros = R * Rwc_orb;
    const Eigen::Vector3f twc_ros = R * twc_orb;

    Eigen::Quaternionf q(Rwc_ros);
    q.normalize();

    geometry_msgs::TransformStamped tfm;
    tfm.header.stamp = stamp;
    tfm.header.frame_id = frame_id_map_;
    tfm.child_frame_id = frame_id_camera_;
    tfm.transform.translation.x = twc_ros.x();
    tfm.transform.translation.y = twc_ros.y();
    tfm.transform.translation.z = twc_ros.z();
    tfm.transform.rotation.x = q.x();
    tfm.transform.rotation.y = q.y();
    tfm.transform.rotation.z = q.z();
    tfm.transform.rotation.w = q.w();

    if (publish_tf) {
        tf_br_.sendTransform(tfm);
    }

    geometry_msgs::PoseStamped pose;
    pose.header = tfm.header;
    pose.pose.position.x = tfm.transform.translation.x;
    pose.pose.position.y = tfm.transform.translation.y;
    pose.pose.position.z = tfm.transform.translation.z;
    pose.pose.orientation = tfm.transform.rotation;
    pub_pose_.publish(pose);

    // Publish Odometry message for mapping node.
    // IMPORTANT: pose is map->camera, so child_frame_id must be camera frame.
    // Downstream nodes may convert camera->base_link using TF.
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = frame_id_map_;
    odom.child_frame_id = frame_id_camera_;
    odom.pose.pose = pose.pose;
    // Twist is unknown from visual SLAM, leave as zero
    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.angular.z = 0.0;
    pub_odom_.publish(odom);
}

void RosBridge::StartTfKeepalive() {
    if (tf_keepalive_running_) return;
    double rate_hz = 0.0;
    if (const char* env = std::getenv("YDM_ROS_TF_RATE_HZ")) {
        try { rate_hz = std::stod(std::string(env)); } catch (...) { rate_hz = 0.0; }
    }
    if (rate_hz <= 0.0) return;

    tf_keepalive_running_ = true;
    tf_keepalive_thread_ = std::thread(&RosBridge::TfKeepaliveLoop, this, rate_hz);
    tf_keepalive_thread_.detach();
}

void RosBridge::TfKeepaliveLoop(double rate_hz) {
    ros::Rate rate(rate_hz);
    while (ros::ok() && tf_keepalive_running_) {
        Sophus::SE3f twc;
        ros::Time stamp;
        bool has_pose = false;
        {
            std::lock_guard<std::mutex> lock(tf_keepalive_mutex_);
            has_pose = has_last_twc_;
            twc = last_twc_orb_;
            stamp = last_stamp_.isZero() ? ros::Time::now() : last_stamp_;
        }
        if (has_pose) {
            PublishTF(twc, stamp);
        }
        rate.sleep();
    }
}

void RosBridge::StartMapKeepalive() {
    if (map_keepalive_running_) return;
    double rate_hz = 0.0;
    if (const char* env = std::getenv("YDM_ROS_MAP_RATE_HZ")) {
        try { rate_hz = std::stod(std::string(env)); } catch (...) { rate_hz = 0.0; }
    }
    if (rate_hz <= 0.0) return;

    map_keepalive_running_ = true;
    map_keepalive_thread_ = std::thread(&RosBridge::MapKeepaliveLoop, this, rate_hz);
    map_keepalive_thread_.detach();
}

void RosBridge::MapKeepaliveLoop(double rate_hz) {
    ros::Rate rate(rate_hz);
    while (ros::ok() && map_keepalive_running_) {
        sensor_msgs::PointCloud2 msg;
        bool has_msg = false;
        {
            std::lock_guard<std::mutex> lock(map_keepalive_mutex_);
            has_msg = has_last_static_map_;
            if (has_msg) msg = last_static_map_msg_;
        }
        if (has_msg) {
            msg.header.stamp = ros::Time::now();
            pub_static_map_.publish(msg);
        }
        rate.sleep();
    }
}

void RosBridge::PublishCameraCloud(
    const pcl::PointCloud<pcl::PointXYZRGBA>& static_cam_orb,
    const pcl::PointCloud<pcl::PointXYZRGBA>* static_semantic_cam_orb,
    const pcl::PointCloud<pcl::PointXYZRGBA>* dynamic_cam_orb,
    const pcl::PointCloud<pcl::PointXYZRGBA>* free_space_cam_orb,
    const Sophus::SE3f& Twc_orb,
    double timestamp_sec)
{
    EnsureInit();
    if (!IsReady()) return;

    // ✅ 动态概率集成说明：
    // ===========================================
    // Point云的 alpha 通道编码动态概率：
    //   alpha = 255 * (1 - p_dyn) = 255 * w_static
    //   - alpha = 0   → p_dyn = 1.0 (完全动态，如行人)
    //   - alpha = 255 → p_dyn = 0.0 (完全静态，如墙壁)
    //   - alpha = 128 → p_dyn = 0.5 (不确定)
    //
    // 🎯 OctoMap/Costmap 可利用此信息：
    //   1. 动态点云 (/ydm/dynamic_cloud_cam) 用于clearing，不marking
    //   2. 静态点云 (/ydm/static_cloud_cam) 的alpha作为置信度权重
    //   3. 自由空间 (/ydm/free_space_cloud_cam) 强制clearing深度前端
    // ===========================================

    const ros::Time stamp = SelectStamp(timestamp_sec);

    // Publish TF/pose
    PublishTF(Twc_orb, stamp);

    {
        std::lock_guard<std::mutex> lock(tf_keepalive_mutex_);
        last_twc_orb_ = Twc_orb;
        last_stamp_ = stamp;
        has_last_twc_ = true;
    }

    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(static_cam_orb, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_camera_;
    pub_static_.publish(msg);

    if (static_semantic_cam_orb && !static_semantic_cam_orb->empty())
    {
        sensor_msgs::PointCloud2 msgs;
        pcl::toROSMsg(*static_semantic_cam_orb, msgs);
        msgs.header.stamp = stamp;
        msgs.header.frame_id = frame_id_camera_;
        pub_static_semantic_.publish(msgs);
    }

    if (dynamic_cam_orb && !dynamic_cam_orb->empty()) {
        sensor_msgs::PointCloud2 msgd;
        pcl::toROSMsg(*dynamic_cam_orb, msgd);
        msgd.header.stamp = stamp;
        msgd.header.frame_id = frame_id_camera_;
        pub_dynamic_.publish(msgd);
    }

    if (free_space_cam_orb && !free_space_cam_orb->empty()) {
        sensor_msgs::PointCloud2 msgf;
        pcl::toROSMsg(*free_space_cam_orb, msgf);
        msgf.header.stamp = stamp;
        msgf.header.frame_id = frame_id_camera_;
        pub_free_space_.publish(msgf);
    }
}

void RosBridge::PublishMapCloud(
    const pcl::PointCloud<pcl::PointXYZRGBA>& static_map_orb,
    const pcl::PointCloud<pcl::PointXYZRGBA>* dynamic_map_orb,
    double timestamp_sec)
{
    EnsureInit();
    if (!IsReady()) return;

    const ros::Time stamp = SelectStamp(timestamp_sec);

    // Convert ORB world clouds into ROS map axes.
    const Eigen::Matrix3f R = R_orb_to_ros();

    pcl::PointCloud<pcl::PointXYZRGBA> cloud_ros;
    cloud_ros.reserve(static_map_orb.size());
    for (const auto& p : static_map_orb.points) {
        pcl::PointXYZRGBA q = p;
        const Eigen::Vector3f v(p.x, p.y, p.z);
        const Eigen::Vector3f vr = R * v;
        q.x = vr.x();
        q.y = vr.y();
        q.z = vr.z();
        cloud_ros.points.push_back(q);
    }
    cloud_ros.width = cloud_ros.points.size();
    cloud_ros.height = 1;
    cloud_ros.is_dense = true;

    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(cloud_ros, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_map_;
    pub_static_map_.publish(msg);
    {
        std::lock_guard<std::mutex> lock(map_keepalive_mutex_);
        last_static_map_msg_ = msg;
        has_last_static_map_ = true;
    }

    if (dynamic_map_orb && !dynamic_map_orb->empty()) {
        pcl::PointCloud<pcl::PointXYZRGBA> cloud_dyn_ros;
        cloud_dyn_ros.reserve(dynamic_map_orb->size());
        for (const auto& p : dynamic_map_orb->points) {
            pcl::PointXYZRGBA q = p;
            const Eigen::Vector3f v(p.x, p.y, p.z);
            const Eigen::Vector3f vr = R * v;
            q.x = vr.x();
            q.y = vr.y();
            q.z = vr.z();
            cloud_dyn_ros.points.push_back(q);
        }
        cloud_dyn_ros.width = cloud_dyn_ros.points.size();
        cloud_dyn_ros.height = 1;
        cloud_dyn_ros.is_dense = true;

        sensor_msgs::PointCloud2 msgd;
        pcl::toROSMsg(cloud_dyn_ros, msgd);
        msgd.header.stamp = stamp;
        msgd.header.frame_id = frame_id_map_;
        pub_dynamic_map_.publish(msgd);
    }
}

void RosBridge::PublishMapReset() {
    EnsureInit();
    if (!IsReady()) return;
    std_msgs::Empty msg;
    pub_map_reset_.publish(msg);
}

void RosBridge::PublishPose(const Sophus::SE3f& Twc_orb, double timestamp_sec) {
    EnsureInit();
    if (!IsReady()) return;

    const ros::Time stamp = SelectStamp(timestamp_sec);
    
    // Call the internal private method to do the actual broadcasting
    PublishTF(Twc_orb, stamp);

    // Update keepalive state so the thread has the latest pose
    {
        std::lock_guard<std::mutex> lock(tf_keepalive_mutex_);
        last_twc_orb_ = Twc_orb;
        last_stamp_ = stamp;
        has_last_twc_ = true;
    }
}

} // namespace ORB_SLAM3

#endif // YDM_WITH_ROS
