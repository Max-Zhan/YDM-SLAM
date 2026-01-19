#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <cv_bridge/cv_bridge.h>

#include "System.h"

using ORB_SLAM3::System;

class RGBDROS
{
public:
    RGBDROS(System* slam, const std::string& rgb_topic, const std::string& depth_topic, int queue_size)
        : mpSLAM(slam),
          sub_rgb_(nh_, rgb_topic, queue_size),
          sub_depth_(nh_, depth_topic, queue_size),
          sync_(SyncPolicy(queue_size), sub_rgb_, sub_depth_)
    {
        sync_.registerCallback(boost::bind(&RGBDROS::GrabRGBD, this, _1, _2));
    }

    void Spin() { ros::spin(); }

private:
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
        {
            ROS_WARN_THROTTLE(2.0, "Received empty RGB or depth image; waiting for valid frames.");
            return;
        }

        if (imRGB.cols <= 0 || imRGB.rows <= 0 || imD.cols <= 0 || imD.rows <= 0)
        {
            ROS_WARN_THROTTLE(2.0, "Received invalid image size: rgb(%dx%d) depth(%dx%d)",
                              imRGB.cols, imRGB.rows, imD.cols, imD.rows);
            return;
        }

        if (imRGB.size() != imD.size())
        {
            ROS_WARN_THROTTLE(2.0, "RGB/Depth size mismatch: rgb(%dx%d) depth(%dx%d). Check topics/registration.",
                              imRGB.cols, imRGB.rows, imD.cols, imD.rows);
            return;
        }

        const double t = msgRGB->header.stamp.toSec();
        mpSLAM->TrackRGBD(imRGB, imD, t);
    }

    System* mpSLAM;
    ros::NodeHandle nh_;
    message_filters::Subscriber<sensor_msgs::Image> sub_rgb_;
    message_filters::Subscriber<sensor_msgs::Image> sub_depth_;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
    message_filters::Synchronizer<SyncPolicy> sync_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "orbslam3_rgbd");
    if (argc < 3)
    {
        std::cerr << "Usage: rgbd_ros path_to_vocabulary path_to_settings" << std::endl;
        return 1;
    }

    const std::string vocab_path = argv[1];
    const std::string settings_path = argv[2];

    ros::NodeHandle nh("~");
    std::string rgb_topic = "/camera/rgb/image_raw";
    std::string depth_topic = "/camera/depth/image_raw";
    int queue_size = 10;
    nh.param("rgb_topic", rgb_topic, rgb_topic);
    nh.param("depth_topic", depth_topic, depth_topic);
    nh.param("queue_size", queue_size, queue_size);

    System SLAM(vocab_path, settings_path, System::RGBD, true);
    RGBDROS node(&SLAM, rgb_topic, depth_topic, queue_size);

    node.Spin();

    SLAM.Shutdown();
    return 0;
}
