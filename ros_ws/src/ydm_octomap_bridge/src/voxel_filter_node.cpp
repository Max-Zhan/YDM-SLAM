/**
 * VoxelGrid pre-filter node for OctoMap point cloud input.
 * 
 * Purpose: Apply pcl::VoxelGrid downsampling before OctoMap insertion to reduce
 *          noise accumulation and drift artifacts in incremental mapping without
 *          backend loop closure.
 * 
 * Strategy (from gitcode/semantic_exploration):
 *   - Leaf size = OctoMap resolution (typically 0.20-0.25m)
 *   - Reduces redundant points within same voxel
 *   - Mitigates pose jump artifacts by spatial averaging
 * 
 * Usage:
 *   rosrun ydm_octomap_bridge voxel_filter_node _input_cloud:=/ydm/static_cloud_cam \
 *                                                _output_cloud:=/ydm/static_cloud_filtered \
 *                                                _leaf_size:=0.20
 */

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>

class VoxelFilterNode
{
public:
    VoxelFilterNode() : nh_("~")
    {
        // Read parameters
        nh_.param<std::string>("input_cloud", input_topic_, "/ydm/static_cloud_cam");
        nh_.param<std::string>("output_cloud", output_topic_, "/ydm/static_cloud_filtered");
        nh_.param<double>("leaf_size", leaf_size_, 0.20);

        ROS_INFO("[VoxelFilter] Input: %s", input_topic_.c_str());
        ROS_INFO("[VoxelFilter] Output: %s", output_topic_.c_str());
        ROS_INFO("[VoxelFilter] Leaf size: %.3f m", leaf_size_);

        // Setup subscriber and publisher
        cloud_sub_ = nh_.subscribe(input_topic_, 1, &VoxelFilterNode::cloudCallback, this);
        cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1);
    }

private:
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input_msg)
    {
        // Convert ROS message to PCL point cloud
        pcl::PCLPointCloud2::Ptr input_pcl(new pcl::PCLPointCloud2);
        pcl_conversions::toPCL(*input_msg, *input_pcl);

        // Apply VoxelGrid filter
        pcl::PCLPointCloud2::Ptr filtered_pcl(new pcl::PCLPointCloud2);
        pcl::VoxelGrid<pcl::PCLPointCloud2> voxel_filter;
        voxel_filter.setInputCloud(input_pcl);
        voxel_filter.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
        voxel_filter.filter(*filtered_pcl);

        // Convert back to ROS message
        sensor_msgs::PointCloud2 output_msg;
        pcl_conversions::fromPCL(*filtered_pcl, output_msg);

        // Preserve header (timestamp and frame_id)
        output_msg.header = input_msg->header;

        // Publish filtered cloud
        cloud_pub_.publish(output_msg);

        // Debug statistics
        static int count = 0;
        if (++count % 30 == 0) {
            int input_points = input_msg->width * input_msg->height;
            int output_points = output_msg.width * output_msg.height;
            double reduction = 100.0 * (1.0 - (double)output_points / input_points);
            ROS_INFO("[VoxelFilter] Points: %d → %d (%.1f%% reduction)",
                     input_points, output_points, reduction);
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher cloud_pub_;

    std::string input_topic_;
    std::string output_topic_;
    double leaf_size_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "voxel_filter_node");
    VoxelFilterNode node;
    ROS_INFO("[VoxelFilter] Node started");
    ros::spin();
    return 0;
}
