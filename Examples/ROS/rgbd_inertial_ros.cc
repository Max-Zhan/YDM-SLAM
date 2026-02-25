#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <cv_bridge/cv_bridge.h>

#include <mutex>
#include <memory>
#include <vector>
#include <fstream>
#include <ctime>
#include <iomanip>
#include <sstream>

#include "System.h"
#include "ImuTypes.h"
#include <sophus/se3.hpp>

using ORB_SLAM3::System;

static std::string makeLogPath()
{
    auto now = std::time(nullptr);
    std::ostringstream ss;
    ss << "/home/max/ActiveSLAM/diagnosis_logs/"
       << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S")
       << "_imu_diag.csv";
    return ss.str();
}

class RGBDInertialROS
{
public:
    RGBDInertialROS(System* slam, const std::string& rgb_topic,
                    const std::string& depth_topic, const std::string& imu_topic,
                    int queue_size)
        : mpSLAM(slam),
          sub_rgb_(nh_, rgb_topic, queue_size),
          sub_depth_(nh_, depth_topic, queue_size),
          sync_(SyncPolicy(queue_size), sub_rgb_, sub_depth_),
          last_imu_t_(-1.0),
          min_imu_interval_(0.005)
    {
        // Open diagnosis log
        log_path_ = makeLogPath();
        log_file_.open(log_path_);
        if (log_file_.is_open())
        {
            log_file_ << "type,stamp,ax_raw,ay_raw,az_raw,ax_corr,ay_corr,az_corr,"
                       << "gx,gy,gz,qw,qx,qy,qz,imu_buf_size,img_imu_count" << std::endl;
            ROS_INFO("Diagnosis log: %s", log_path_.c_str());
        }
        else
        {
            ROS_WARN("Failed to open diagnosis log: %s", log_path_.c_str());
        }

        sync_.registerCallback(boost::bind(&RGBDInertialROS::GrabRGBD, this, _1, _2));

        // IMU on separate callback queue to avoid starving image sync at ~1000Hz
        nh_imu_.setCallbackQueue(&imu_queue_);
        sub_imu_ = nh_imu_.subscribe(imu_topic, 1000, &RGBDInertialROS::GrabImu, this);
        imu_spinner_.reset(new ros::AsyncSpinner(1, &imu_queue_));
        imu_spinner_->start();

        ROS_INFO("RGB-D Inertial node started. IMU: %s, RGB: %s, Depth: %s",
                 imu_topic.c_str(), rgb_topic.c_str(), depth_topic.c_str());
    }

    ~RGBDInertialROS()
    {
        if (log_file_.is_open())
        {
            log_file_.close();
            std::cerr << "[DIAG] Log saved: " << log_path_ << std::endl;
        }
    }

    void Spin() { ros::spin(); }

private:
    void GrabImu(const sensor_msgs::ImuConstPtr& msg)
    {
        double t = msg->header.stamp.toSec();

        // Downsample to ~200Hz
        if (last_imu_t_ > 0 && (t - last_imu_t_) < min_imu_interval_)
            return;
        last_imu_t_ = t;

        double ax_raw = msg->linear_acceleration.x;
        double ay_raw = msg->linear_acceleration.y;
        double az_raw = msg->linear_acceleration.z;

        // libgazebo_ros_imu_sensor.so reports raw IMU including gravity.
        // No compensation needed.
        double ax = ax_raw;
        double ay = ay_raw;
        double az = az_raw;

        std::lock_guard<std::mutex> lock(imu_mutex_);
        imu_buffer_.push_back(ORB_SLAM3::IMU::Point(
            ax, ay, az,
            msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z,
            t));
        imu_count_++;

        // Log every 10th sample (~20Hz) to avoid huge files
        if (log_file_.is_open() && imu_count_ % 10 == 0)
        {
            log_file_ << "IMU," << std::fixed << std::setprecision(6) << t << ","
                       << ax_raw << "," << ay_raw << "," << az_raw << ","
                       << ax << "," << ay << "," << az << ","
                       << msg->angular_velocity.x << "," << msg->angular_velocity.y << ","
                       << msg->angular_velocity.z << ","
                       << msg->orientation.w << "," << msg->orientation.x << ","
                       << msg->orientation.y << "," << msg->orientation.z << ","
                       << imu_buffer_.size() << ",0" << std::endl;
        }

        // First few samples: print to terminal for quick check
        if (imu_count_ <= 5 || imu_count_ % 200 == 0)
            std::cerr << "[IMU #" << imu_count_ << "] raw=(" << ax_raw << "," << ay_raw << "," << az_raw
                      << ") corr=(" << ax << "," << ay << "," << az << ")" << std::endl;
    }
// __CONTINUE_HERE__

    void GrabRGBD(const sensor_msgs::ImageConstPtr& msgRGB, const sensor_msgs::ImageConstPtr& msgD)
    {
        cv_bridge::CvImageConstPtr cv_ptr_rgb;
        cv_bridge::CvImageConstPtr cv_ptr_d;
        try
        {
            cv_ptr_rgb = cv_bridge::toCvShare(msgRGB);
            cv_ptr_d = cv_bridge::toCvShare(msgD);
        }
        catch (const cv_bridge::Exception& e)
        {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat imRGB = cv_ptr_rgb->image;
        cv::Mat imD = cv_ptr_d->image;

        if (imRGB.empty() || imD.empty())
            return;
        if (imRGB.size() != imD.size())
            return;

        std::vector<ORB_SLAM3::IMU::Point> vImuMeas;
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            vImuMeas = imu_buffer_;
            imu_buffer_.clear();
        }

        const double t = msgRGB->header.stamp.toSec();
        img_count_++;

        // Log image event
        if (log_file_.is_open())
        {
            log_file_ << "IMG," << std::fixed << std::setprecision(6) << t
                       << ",0,0,0,0,0,0,0,0,0,0,0,0,0,"
                       << vImuMeas.size() << "," << vImuMeas.size() << std::endl;
        }

        // First few + periodic terminal output
        if (img_count_ <= 3 || img_count_ % 30 == 0)
            std::cerr << "[IMG #" << img_count_ << "] stamp=" << t
                      << " imu_meas=" << vImuMeas.size() << std::endl;

        Sophus::SE3f pose = mpSLAM->TrackRGBD(imRGB, imD, t, vImuMeas);

        // Log pose from SLAM
        int state = mpSLAM->GetTrackingState();
        Eigen::Vector3f trans = pose.translation();
        Eigen::Quaternionf quat = pose.unit_quaternion();
        bool pose_valid = (trans.norm() > 1e-8 || quat.w() != 1.0f);

        if (log_file_.is_open())
        {
            log_file_ << "POSE," << std::fixed << std::setprecision(6) << t << ","
                       << trans.x() << "," << trans.y() << "," << trans.z() << ","
                       << quat.x() << "," << quat.y() << "," << quat.z() << ","
                       << quat.w() << ",0,0,0,0,0,"
                       << state << "," << (pose_valid ? 1 : 0) << std::endl;
        }

        if (img_count_ <= 5 || img_count_ % 10 == 0)
            std::cerr << "[POSE #" << img_count_ << "] state=" << state
                      << " pos=(" << trans.x() << "," << trans.y() << "," << trans.z()
                      << ") valid=" << pose_valid << std::endl;
    }

    System* mpSLAM;
    ros::NodeHandle nh_;
    ros::NodeHandle nh_imu_;
    ros::CallbackQueue imu_queue_;
    std::unique_ptr<ros::AsyncSpinner> imu_spinner_;
    message_filters::Subscriber<sensor_msgs::Image> sub_rgb_;
    message_filters::Subscriber<sensor_msgs::Image> sub_depth_;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
    message_filters::Synchronizer<SyncPolicy> sync_;

    ros::Subscriber sub_imu_;
    std::mutex imu_mutex_;
    std::vector<ORB_SLAM3::IMU::Point> imu_buffer_;
    double last_imu_t_;
    const double min_imu_interval_;
    int imu_count_ = 0;
    int img_count_ = 0;

    std::ofstream log_file_;
    std::string log_path_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "orbslam3_rgbd_inertial");
    if (argc < 3)
    {
        std::cerr << "Usage: rgbd_inertial_ros path_to_vocabulary path_to_settings" << std::endl;
        return 1;
    }

    const std::string vocab_path = argv[1];
    const std::string settings_path = argv[2];

    ros::NodeHandle nh("~");
    std::string rgb_topic = "/camera/rgb/image_raw";
    std::string depth_topic = "/camera/depth/image_raw";
    std::string imu_topic = "/imu";
    int queue_size = 10;
    nh.param("rgb_topic", rgb_topic, rgb_topic);
    nh.param("depth_topic", depth_topic, depth_topic);
    nh.param("imu_topic", imu_topic, imu_topic);
    nh.param("queue_size", queue_size, queue_size);

    System SLAM(vocab_path, settings_path, System::IMU_RGBD, true);
    RGBDInertialROS node(&SLAM, rgb_topic, depth_topic, imu_topic, queue_size);

    node.Spin();

    SLAM.Shutdown();
    return 0;
}
