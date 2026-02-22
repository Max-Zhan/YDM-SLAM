#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "map_odom_tf_bridge");
  ros::NodeHandle nh("~");

  std::string map_frame;
  std::string odom_frame;
  std::string camera_frame;
  std::string pose_topic;
  double rate_hz = 30.0;
  bool enable_jump_filter = true;
  double max_jump_trans = 1.0;
  double max_jump_yaw = 1.0;
  double future_stamp_sec = 0.05;
  double pose_stale_sec = 0.5;
  bool flatten_z = false;
  bool flatten_roll_pitch = false;
  bool use_identity = false;  // For Gazebo simulation: publish identity map->odom

  nh.param<std::string>("map_frame", map_frame, std::string("map"));
  nh.param<std::string>("odom_frame", odom_frame, std::string("odom"));
  nh.param<std::string>("camera_frame", camera_frame, std::string("ydm_camera"));
  nh.param<std::string>("pose_topic", pose_topic, std::string("/ydm/camera_pose"));
  nh.param<double>("rate_hz", rate_hz, 30.0);
  nh.param<bool>("enable_jump_filter", enable_jump_filter, true);
  nh.param<double>("max_jump_trans", max_jump_trans, 1.0);
  nh.param<double>("max_jump_yaw", max_jump_yaw, 1.0);
  nh.param<double>("future_stamp_sec", future_stamp_sec, 0.05);
  nh.param<double>("pose_stale_sec", pose_stale_sec, 0.5);
  nh.param<bool>("flatten_z", flatten_z, false);
  nh.param<bool>("flatten_roll_pitch", flatten_roll_pitch, false);
  nh.param<bool>("use_identity", use_identity, false);

  tf2_ros::Buffer tf_buffer(ros::Duration(120.0));
  tf2_ros::TransformListener tf_listener(tf_buffer);
  tf2_ros::TransformBroadcaster tf_broadcaster;

  ros::Rate rate(std::max(1.0, rate_hz));

  geometry_msgs::PoseStamped last_pose;
  bool has_pose = false;
  bool has_last_out = false;
  tf2::Transform last_map_odom;
  auto publish_last = [&](const ros::Time& now) {
    if (!has_last_out) return;
    geometry_msgs::TransformStamped out;
    out.header.stamp = now + ros::Duration(std::max(0.0, future_stamp_sec));
    out.header.frame_id = map_frame;
    out.child_frame_id = odom_frame;
    out.transform = tf2::toMsg(last_map_odom);
    tf_broadcaster.sendTransform(out);
  };
  auto pose_cb = [&](const geometry_msgs::PoseStamped::ConstPtr& msg) {
    last_pose = *msg;
    has_pose = true;
  };
  ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(pose_topic, 1, pose_cb);

  ROS_INFO_STREAM("[map_odom_tf_bridge] map_frame=" << map_frame << " odom_frame=" << odom_frame
                                                    << " camera_frame=" << camera_frame
                                                    << " rate_hz=" << rate_hz);
  ROS_INFO_STREAM("[map_odom_tf_bridge] Publishing TF: " << map_frame << " -> " << odom_frame
                                                         << " using (/ydm/camera_pose as map->camera) and (odom->camera)");
  ROS_INFO_STREAM("[map_odom_tf_bridge] pose_topic=" << pose_topic);
  ROS_INFO_STREAM("[map_odom_tf_bridge] flatten_z=" << (flatten_z ? "true" : "false")
                                                    << " flatten_roll_pitch=" << (flatten_roll_pitch ? "true" : "false"));
  ROS_INFO_STREAM("[map_odom_tf_bridge] use_identity=" << (use_identity ? "true (Gazebo mode: map==odom)" : "false"));

  // If use_identity mode, just publish identity transform without needing camera_pose
  if (use_identity) {
    ROS_INFO("[map_odom_tf_bridge] Identity mode: publishing map->odom as identity transform");
    while (ros::ok()) {
      geometry_msgs::TransformStamped out;
      out.header.stamp = ros::Time::now() + ros::Duration(std::max(0.0, future_stamp_sec));
      out.header.frame_id = map_frame;
      out.child_frame_id = odom_frame;
      out.transform.translation.x = 0.0;
      out.transform.translation.y = 0.0;
      out.transform.translation.z = 0.0;
      out.transform.rotation.x = 0.0;
      out.transform.rotation.y = 0.0;
      out.transform.rotation.z = 0.0;
      out.transform.rotation.w = 1.0;
      tf_broadcaster.sendTransform(out);
      rate.sleep();
    }
    return 0;
  }

  while (ros::ok()) {
    ros::spinOnce();

    if (!has_pose) {
      ROS_WARN_THROTTLE(5.0, "[map_odom_tf_bridge] Waiting for %s ...", pose_topic.c_str());
      rate.sleep();
      continue;
    }

    // Prefer pose time, but freeze map->odom when the pose stamp is missing/stale.
    ros::Time stamp = last_pose.header.stamp;
    const ros::Time now = ros::Time::now();
    bool pose_stale = false;
    double dt = 0.0;
    if (stamp.isZero())
    {
      ROS_WARN_THROTTLE(2.0, "[map_odom_tf_bridge] camera_pose stamp is zero; freezing map->odom");
      pose_stale = true;
    }
    else if (pose_stale_sec > 0.0)
    {
      dt = (now - stamp).toSec();
      if (dt > pose_stale_sec || dt < -pose_stale_sec)
      {
        ROS_WARN_THROTTLE(2.0,
                          "[map_odom_tf_bridge] camera_pose stamp stale (dt=%.2fs); freezing map->odom",
                          dt);
        pose_stale = true;
      }
    }

    if (pose_stale)
    {
      publish_last(now);
      rate.sleep();
      continue;
    }

    geometry_msgs::TransformStamped tf_odom_cam;
    geometry_msgs::TransformStamped tf_map_cam;
    try {
      // Try strict lookup first
      tf_odom_cam = tf_buffer.lookupTransform(odom_frame, camera_frame, stamp, ros::Duration(0.1));
    } catch (const tf2::TransformException& ex) {
      // If specific time fails (e.g. slight lag or buffer miss), try latest transform
      ROS_WARN_THROTTLE(5.0, "[map_odom_tf_bridge] TF lookup for time %.3f failed: %s. Falling back to latest transform.", stamp.toSec(), ex.what());
      try {
        tf_odom_cam = tf_buffer.lookupTransform(odom_frame, camera_frame, ros::Time(0));
      } catch (const tf2::TransformException& ex2) {
        ROS_WARN_THROTTLE(5.0, "[map_odom_tf_bridge] Latest TF lookup also failed: %s", ex2.what());
        publish_last(now);
        rate.sleep();
        continue;
      }
    }

    // Treat /ydm/camera_pose as T_map_cam.
    if (!last_pose.header.frame_id.empty() && last_pose.header.frame_id != map_frame) {
      ROS_WARN_THROTTLE(2.0,
                        "[map_odom_tf_bridge] camera_pose frame_id is '%s' but map_frame is '%s' (expected match)",
                        last_pose.header.frame_id.c_str(),
                        map_frame.c_str());
    }
    tf_map_cam.header.stamp = stamp;
    tf_map_cam.header.frame_id = map_frame;
    tf_map_cam.child_frame_id = camera_frame;
    tf_map_cam.transform.translation.x = last_pose.pose.position.x;
    tf_map_cam.transform.translation.y = last_pose.pose.position.y;
    tf_map_cam.transform.translation.z = last_pose.pose.position.z;
    tf_map_cam.transform.rotation = last_pose.pose.orientation;

    tf2::Transform T_map_cam;
    tf2::Transform T_odom_cam;
    tf2::fromMsg(tf_map_cam.transform, T_map_cam);
    tf2::fromMsg(tf_odom_cam.transform, T_odom_cam);

    // T_map_odom = T_map_cam * inv(T_odom_cam)
    const tf2::Transform T_map_odom_raw = T_map_cam * T_odom_cam.inverse();

    // Optional: flatten map->odom for 2D navigation (remove z / roll / pitch).
    tf2::Transform T_map_odom = T_map_odom_raw;
    if (flatten_z)
    {
      tf2::Vector3 origin = T_map_odom.getOrigin();
      origin.setZ(0.0);
      T_map_odom.setOrigin(origin);
    }
    if (flatten_roll_pitch)
    {
      const double yaw = tf2::getYaw(T_map_odom.getRotation());
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw);
      q.normalize();
      T_map_odom.setRotation(q);
    }

    if (enable_jump_filter && has_last_out)
    {
      const tf2::Vector3 dt = T_map_odom.getOrigin() - last_map_odom.getOrigin();
      const double d_trans = dt.length();
      const double yaw = tf2::getYaw(T_map_odom.getRotation());
      const double last_yaw = tf2::getYaw(last_map_odom.getRotation());
      const double d_yaw = std::fabs(std::atan2(std::sin(yaw - last_yaw), std::cos(yaw - last_yaw)));
      if (d_trans > max_jump_trans || d_yaw > max_jump_yaw)
      {
        ROS_WARN_THROTTLE(1.0, "[map_odom_tf_bridge] jump filtered (d_trans=%.3f, d_yaw=%.3f)", d_trans, d_yaw);
        publish_last(now);
        rate.sleep();
        continue;
      }
    }

    geometry_msgs::TransformStamped out;
    // We must publish with current time so move_base accepts it, 
    // assuming map->odom drift is slow-varying.
    // Stamp slightly into the future to avoid tiny "extrapolation into the future"
    // errors when consumers request transforms at "now".
    out.header.stamp = ros::Time::now() + ros::Duration(std::max(0.0, future_stamp_sec));
    out.header.frame_id = map_frame;
    out.child_frame_id = odom_frame;
    out.transform = tf2::toMsg(T_map_odom);

    tf_broadcaster.sendTransform(out);

    last_map_odom = T_map_odom;
    has_last_out = true;

    rate.sleep();
  }

  return 0;
}
