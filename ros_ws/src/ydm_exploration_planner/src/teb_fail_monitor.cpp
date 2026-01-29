#include <ros/ros.h>

#include <actionlib_msgs/GoalStatusArray.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Int32.h>

#include <cmath>
#include <string>

namespace ydm_exploration_planner
{
class TebFailMonitor
{
public:
    TebFailMonitor()
    {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");

        pnh.param<std::string>("cmd_vel_topic", cmd_vel_topic_, std::string("/cmd_vel"));
        pnh.param<std::string>("status_topic", status_topic_, std::string("/move_base/status"));
        pnh.param<std::string>("local_plan_topic", local_plan_topic_, std::string("/move_base/TebLocalPlannerROS/local_plan"));
        pnh.param<std::string>("fail_count_topic", fail_count_topic_, std::string("/ydm/teb_fail_count"));
        pnh.param<int>("fail_count_threshold", fail_count_threshold_, 10);
        pnh.param<double>("zero_vel_th", zero_vel_th_, 0.02);
        pnh.param<double>("check_rate_hz", check_rate_hz_, 5.0);

        sub_cmd_vel_ = nh.subscribe(cmd_vel_topic_, 1, &TebFailMonitor::OnCmdVel, this);
        sub_status_ = nh.subscribe(status_topic_, 1, &TebFailMonitor::OnStatus, this);
        sub_local_plan_ = nh.subscribe(local_plan_topic_, 1, &TebFailMonitor::OnLocalPlan, this);

        pub_fail_count_ = nh.advertise<std_msgs::Int32>(fail_count_topic_, 1, true);

        timer_ = nh.createTimer(ros::Duration(1.0 / std::max(1e-3, check_rate_hz_)), &TebFailMonitor::OnTimer, this);
    }

private:
    void OnCmdVel(const geometry_msgs::Twist::ConstPtr& msg)
    {
        last_cmd_vel_ = *msg;
        last_cmd_time_ = ros::Time::now();
    }

    void OnStatus(const actionlib_msgs::GoalStatusArray::ConstPtr& msg)
    {
        has_active_goal_ = false;
        for (const auto& st : msg->status_list)
        {
            if (st.status == actionlib_msgs::GoalStatus::ACTIVE || st.status == actionlib_msgs::GoalStatus::PENDING)
            {
                has_active_goal_ = true;
                break;
            }
        }
    }

    void OnLocalPlan(const nav_msgs::Path::ConstPtr& msg)
    {
        last_local_plan_size_ = static_cast<int>(msg->poses.size());
        last_plan_time_ = ros::Time::now();
    }

    void OnTimer(const ros::TimerEvent&)
    {
        if (!has_active_goal_)
        {
            fail_count_ = 0;
        }
        else
        {
            const double speed = std::hypot(last_cmd_vel_.linear.x, last_cmd_vel_.linear.y);
            const bool near_zero = speed < zero_vel_th_ && std::abs(last_cmd_vel_.angular.z) < zero_vel_th_;
            const bool stale_plan = (ros::Time::now() - last_plan_time_).toSec() > 1.0;
            const bool empty_plan = last_local_plan_size_ == 0;

            if (near_zero && (stale_plan || empty_plan))
            {
                fail_count_ = std::min(fail_count_ + 1, fail_count_threshold_ * 2);
            }
            else
            {
                fail_count_ = std::max(0, fail_count_ - 1);
            }
        }

        std_msgs::Int32 msg;
        msg.data = fail_count_;
        pub_fail_count_.publish(msg);
    }

    ros::Subscriber sub_cmd_vel_;
    ros::Subscriber sub_status_;
    ros::Subscriber sub_local_plan_;
    ros::Publisher pub_fail_count_;
    ros::Timer timer_;

    std::string cmd_vel_topic_;
    std::string status_topic_;
    std::string local_plan_topic_;
    std::string fail_count_topic_;

    int fail_count_threshold_ = 10;
    int fail_count_ = 0;
    int last_local_plan_size_ = 0;
    double zero_vel_th_ = 0.02;
    double check_rate_hz_ = 5.0;

    bool has_active_goal_ = false;
    geometry_msgs::Twist last_cmd_vel_;
    ros::Time last_cmd_time_;
    ros::Time last_plan_time_;
};
} // namespace ydm_exploration_planner

int main(int argc, char** argv)
{
    ros::init(argc, argv, "teb_fail_monitor");
    ydm_exploration_planner::TebFailMonitor node;
    ros::spin();
    return 0;
}
