#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Int32.h>
#include <visualization_msgs/MarkerArray.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <mutex>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ydm_exploration_planner
{
class FrontierExplorer
{
public:
    FrontierExplorer(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh)
        , pnh_(pnh)
        , tf_buffer_()
        , tf_listener_(tf_buffer_)
    {
        LoadParams();
        SetupPubSub();
        StartTimer();
    }

private:
    struct GridMeta
    {
        double resolution = 0.0;
        unsigned int width = 0;
        unsigned int height = 0;
        double origin_x = 0.0;
        double origin_y = 0.0;
    };

    struct Cluster
    {
        int id = -1;
        std::vector<int> cells;
        double centroid_x = 0.0;
        double centroid_y = 0.0;
        geometry_msgs::Point stance;
        bool has_stance = false;
        double cheap_score = 0.0;
        double refined_ig = 0.0;
        double path_cost = std::numeric_limits<double>::infinity();
        double utility = -std::numeric_limits<double>::infinity();
        double free_space_quality = 0.0;  // 自由空间质量评分
        int fail_count = 0;               // 规划失败计数
        nav_msgs::Path path;
    };

    struct DebugStats
    {
        int cycles = 0;
        int no_grid = 0;
        int no_tf = 0;
        int no_frontiers = 0;
        int no_clusters = 0;
        int all_cooldown = 0;
        int no_valid_stance = 0;
        int plan_attempts = 0;
        int plan_fail = 0;
        int constraint_fail = 0;
        int best_missing = 0;
        int reuse_plan = 0;
        int publish_new = 0;
        int goal_reached = 0;
        int lock_active_skipped = 0;
        int frontiers = 0;
        int clusters = 0;
        int valid_clusters = 0;
        int hysteresis_hold = 0;
        int region_switches = 0;      // 区域切换次数
        int queue_refreshes = 0;      // 队列刷新次数
    };

    // 探索区域定义
    struct ExplorationRegion
    {
        int region_id = -1;
        geometry_msgs::Point center;           // 区域中心
        double radius = 5.0;                   // 区域半径 (m)
        std::vector<int> cluster_ids;          // 区域内的 cluster ID
        std::deque<int> visit_sequence;        // TSP 排序后的访问序列
        int total_clusters = 0;
        int visited_clusters = 0;
        bool is_active = false;
    };

    // Frontier 快照（用于变化率检测）
    struct FrontierSnapshot
    {
        ros::Time stamp;
        int total_clusters = 0;
        std::unordered_map<int, geometry_msgs::Point> cluster_centroids;
        std::unordered_set<int> cluster_ids;
    };

    void LoadParams()
    {
        pnh_.param<std::string>("global_costmap_topic", global_costmap_topic_, std::string("/ydm/global_costmap_inflated"));
        pnh_.param<std::string>("global_static_topic", global_static_topic_, std::string("/ydm/global_static"));
        pnh_.param<std::string>("global_dyn_topic", global_dyn_topic_, std::string("/ydm/global_dyn"));
        pnh_.param<std::string>("map_frame", map_frame_, std::string("map"));
        pnh_.param<std::string>("base_frame", base_frame_, std::string("base_link"));
        pnh_.param<double>("publish_rate_hz", publish_rate_hz_, 0.5);

        pnh_.param<std::string>("teb_fail_topic", teb_fail_topic_, std::string("/ydm/teb_fail_count"));
        pnh_.param<int>("fail_count_threshold", fail_count_threshold_, 10);

        pnh_.param<std::string>("planner_type", planner_type_, std::string("rrtstar"));
        pnh_.param<bool>("publish_move_base_goal", publish_move_base_goal_, true);
        pnh_.param<std::string>("move_base_goal_topic", move_base_goal_topic_, std::string("/move_base_simple/goal"));

        pnh_.param<int>("free_th", free_th_, 25);
        pnh_.param<int>("lethal_th", lethal_th_, 100);
        pnh_.param<int>("min_cluster_cells", min_cluster_cells_, 15);
        pnh_.param<double>("r_min", r_min_, 0.6);
        pnh_.param<double>("r_max", r_max_, 1.0);
        pnh_.param<double>("r_step", r_step_, 0.1);
        pnh_.param<double>("stance_angle_step_deg", stance_angle_step_deg_, 15.0);
        pnh_.param<double>("dyn_block_th", dyn_block_th_, 0.65);
        pnh_.param<double>("goal_dyn_check_radius", goal_dyn_check_radius_, 0.75);
        pnh_.param<double>("r_gain", r_gain_, 3.0);
        pnh_.param<int>("top_k", top_k_, 4);
        pnh_.param<double>("r_ig", r_ig_, 4.5);
        pnh_.param<double>("ig_angle_step_deg", ig_angle_step_deg_, 5.0);
        pnh_.param<double>("lambda_dyn", lambda_dyn_, 50.0);
        pnh_.param<double>("lambda_unk", lambda_unk_, 2.0);
        pnh_.param<double>("lambda_free_space", lambda_free_space_, 5.0);
        pnh_.param<double>("lambda_heading", lambda_heading_, 30.0); // 默认 30.0
        pnh_.param<double>("max_yaw_change", max_yaw_change_, 1.57); // 最大允许角度变化 (rad), 默认90度
        pnh_.param<double>("yaw_change_penalty_factor", yaw_change_penalty_factor_, 100.0); // 角度变化的额外惩罚系数
        pnh_.param<bool>("enable_path_smoothing", enable_path_smoothing_, true); // 启用路径平滑
        pnh_.param<int>("path_smooth_iterations", path_smooth_iterations_, 3); // 路径平滑迭代次数
        pnh_.param<double>("free_space_check_radius", free_space_check_radius_, 3.0);
        pnh_.param<double>("min_free_space_clearance", min_free_space_clearance_, 0.6);
        pnh_.param<double>("stability_weight", stability_weight_, 1.0);
        pnh_.param<double>("stability_turn_weight", stability_turn_weight_, 0.6);
        pnh_.param<double>("stability_yaw_weight", stability_yaw_weight_, 0.8);
        pnh_.param<double>("stability_dist_weight", stability_dist_weight_, 1.2);
        pnh_.param<double>("stability_free_weight", stability_free_weight_, 2.0);
        pnh_.param<double>("stability_lethal_weight", stability_lethal_weight_, 2.5);
        pnh_.param<double>("stability_unknown_weight", stability_unknown_weight_, 1.0);
        pnh_.param<double>("goal_safety_radius", goal_safety_radius_, 0.6);
        pnh_.param<double>("goal_free_ratio_min", goal_free_ratio_min_, 0.6);
        pnh_.param<double>("goal_lethal_ratio_max", goal_lethal_ratio_max_, 0.2);
        pnh_.param<double>("goal_unknown_ratio_max", goal_unknown_ratio_max_, 0.35);
        pnh_.param<double>("goal_edge_margin", goal_edge_margin_, 0.5);
        pnh_.param<double>("unknown_ratio_max", unknown_ratio_max_, 0.20);
        pnh_.param<double>("max_unk_run", max_unk_run_, 1.0);
        pnh_.param<double>("unknown_total_max", unknown_total_max_, 3.0);
        pnh_.param<double>("cluster_match_dist", cluster_match_dist_, 2.5);
        pnh_.param<double>("lock_duration", lock_duration_, 10.0);
        pnh_.param<double>("cooldown_duration", cooldown_duration_, 30.0);
        pnh_.param<double>("fail_cooldown_duration", fail_cooldown_duration_, 60.0); // 默认 60s
        pnh_.param<int>("cluster_fail_limit", cluster_fail_limit_, 3);
        pnh_.param<double>("goal_reached_dist", goal_reached_dist_, 0.6);
        pnh_.param<double>("min_replan_interval", min_replan_interval_, 4.0);
        pnh_.param<double>("utility_switch_ratio", utility_switch_ratio_, 1.15);
        pnh_.param<double>("utility_switch_margin", utility_switch_margin_, 0.5);
        pnh_.param<double>("goal_switch_min_time", goal_switch_min_time_, 5.0);
        pnh_.param<double>("goal_switch_min_dist", goal_switch_min_dist_, 2.0);

        pnh_.param<int>("queue_size", queue_size_, 6);
        pnh_.param<double>("queue_refresh_interval", queue_refresh_interval_, 12.0);
        pnh_.param<double>("queue_refresh_frontier_ratio", queue_refresh_frontier_ratio_, 0.30);

        // 区域优先探索参数
        pnh_.param<bool>("enable_region_priority", enable_region_priority_, true);
        pnh_.param<double>("region_radius", region_radius_, 5.0);
        pnh_.param<double>("region_completion_threshold", region_completion_threshold_, 0.8);
        pnh_.param<double>("region_switch_penalty", region_switch_penalty_, 2.0);
        pnh_.param<double>("min_remaining_tour_ratio", min_remaining_tour_ratio_, 0.3);

        // TSP 排序
        pnh_.param<bool>("enable_tsp_ordering", enable_tsp_ordering_, true);
        pnh_.param<int>("tsp_max_clusters", tsp_max_clusters_, 8);

        // 相关性衰减（可选）
        pnh_.param<bool>("enable_correlation_decay", enable_correlation_decay_, false);
        pnh_.param<double>("correlation_decay_radius", correlation_decay_radius_, 3.0);
        pnh_.param<double>("correlation_decay_factor", correlation_decay_factor_, 0.3);

        pnh_.param<int>("rrt_max_iters", rrt_max_iters_, 1200);
        pnh_.param<double>("rrt_step", rrt_step_, 0.6);
        pnh_.param<double>("rrt_goal_radius", rrt_goal_radius_, 0.7);
        pnh_.param<double>("rrt_goal_bias", rrt_goal_bias_, 0.15);
        pnh_.param<double>("rrt_rewire_radius", rrt_rewire_radius_, 1.5);
    }

    void SetupPubSub()
    {
        global_costmap_sub_ = nh_.subscribe(global_costmap_topic_, 1, &FrontierExplorer::OnGlobalCostmap, this);
        global_static_sub_ = nh_.subscribe(global_static_topic_, 1, &FrontierExplorer::OnGlobalStatic, this);
        global_dyn_sub_ = nh_.subscribe(global_dyn_topic_, 1, &FrontierExplorer::OnGlobalDyn, this);
        teb_fail_sub_ = nh_.subscribe(teb_fail_topic_, 1, &FrontierExplorer::OnTebFailCount, this);

        frontier_points_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/ydm/frontier_points", 1, true);
        frontier_clusters_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/ydm/frontier_clusters", 1, true);
        selected_goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/ydm/selected_goal", 1, true);
        global_plan_pub_ = nh_.advertise<nav_msgs::Path>("/ydm/global_plan", 1, true);
        selected_cluster_id_pub_ = nh_.advertise<std_msgs::Int32>("/ydm/selected_cluster_id", 1, true);
        cluster_scores_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/ydm/cluster_scores", 1, true);
        move_base_goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(move_base_goal_topic_, 1, true);
    }

    void StartTimer()
    {
        if (publish_rate_hz_ <= 0.0)
        {
            publish_rate_hz_ = 0.5;
        }
        publish_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_hz_), &FrontierExplorer::OnPublishTimer, this);
    }

    void OnGlobalCostmap(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        global_costmap_ = *msg;
        last_costmap_stamp_ = msg->header.stamp;
    }

    void OnGlobalStatic(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        global_static_ = *msg;
        last_static_stamp_ = msg->header.stamp;
    }

    void OnGlobalDyn(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        global_dyn_ = *msg;
        last_dyn_stamp_ = msg->header.stamp;
    }

    void OnTebFailCount(const std_msgs::Int32::ConstPtr& msg)
    {
        teb_fail_count_ = msg->data;
    }

    bool GetRobotPose(geometry_msgs::PoseStamped& pose)
    {
        geometry_msgs::TransformStamped tf_msg;
        try
        {
            tf_msg = tf_buffer_.lookupTransform(map_frame_, base_frame_, ros::Time(0), ros::Duration(0.1));
        }
        catch (const tf2::TransformException& ex)
        {
            ROS_WARN_THROTTLE(2.0, "ydm_frontier_explorer: TF lookup failed: %s", ex.what());
            return false;
        }

        pose.header.stamp = tf_msg.header.stamp.isZero() ? ros::Time::now() : tf_msg.header.stamp;
        pose.header.frame_id = map_frame_;
        pose.pose.position.x = tf_msg.transform.translation.x;
        pose.pose.position.y = tf_msg.transform.translation.y;
        pose.pose.position.z = tf_msg.transform.translation.z;
        pose.pose.orientation = tf_msg.transform.rotation;
        return true;
    }

    static double NormalizeAngle(double a)
    {
        while (a > M_PI)
        {
            a -= 2.0 * M_PI;
        }
        while (a < -M_PI)
        {
            a += 2.0 * M_PI;
        }
        return a;
    }

    static double GetYaw(const geometry_msgs::Quaternion& q)
    {
        const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    static GridMeta GetGridMeta(const nav_msgs::OccupancyGrid& grid)
    {
        GridMeta meta;
        meta.resolution = grid.info.resolution;
        meta.width = grid.info.width;
        meta.height = grid.info.height;
        meta.origin_x = grid.info.origin.position.x;
        meta.origin_y = grid.info.origin.position.y;
        return meta;
    }

    static bool WorldToGrid(const GridMeta& meta, double wx, double wy, int& gx, int& gy)
    {
        if (meta.resolution <= 0.0)
        {
            return false;
        }
        gx = static_cast<int>(std::floor((wx - meta.origin_x) / meta.resolution));
        gy = static_cast<int>(std::floor((wy - meta.origin_y) / meta.resolution));
        if (gx < 0 || gy < 0 || gx >= static_cast<int>(meta.width) || gy >= static_cast<int>(meta.height))
        {
            return false;
        }
        return true;
    }

    static geometry_msgs::Point GridToWorld(const GridMeta& meta, int gx, int gy)
    {
        geometry_msgs::Point p;
        p.x = meta.origin_x + (static_cast<double>(gx) + 0.5) * meta.resolution;
        p.y = meta.origin_y + (static_cast<double>(gy) + 0.5) * meta.resolution;
        p.z = 0.0;
        return p;
    }

    static int Index(const GridMeta& meta, int gx, int gy)
    {
        return gy * static_cast<int>(meta.width) + gx;
    }

    static bool InBounds(const GridMeta& meta, int gx, int gy)
    {
        return gx >= 0 && gy >= 0 && gx < static_cast<int>(meta.width) && gy < static_cast<int>(meta.height);
    }

    static int8_t GetCell(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy)
    {
        if (!InBounds(meta, gx, gy))
        {
            return -1;
        }
        return grid.data[Index(meta, gx, gy)];
    }

    bool IsUnknown(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy) const
    {
        return GetCell(grid, meta, gx, gy) < 0;
    }

    bool IsFree(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy) const
    {
        const int8_t v = GetCell(grid, meta, gx, gy);
        return v >= 0 && v <= free_th_;
    }

    bool IsLethal(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy) const
    {
        const int8_t v = GetCell(grid, meta, gx, gy);
        return v >= lethal_th_;
    }

    double GetDynProb(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy) const
    {
        const int8_t v = GetCell(grid, meta, gx, gy);
        if (v < 0)
        {
            return 0.0;
        }
        return std::min(1.0, std::max(0.0, static_cast<double>(v) / 100.0));
    }

    bool HasValidData(const nav_msgs::OccupancyGrid& grid) const
    {
        return !grid.data.empty() && grid.info.width > 0 && grid.info.height > 0;
    }

    std::vector<int> DetectFrontiers(const nav_msgs::OccupancyGrid& static_grid, const GridMeta& meta)
    {
        std::vector<int> frontiers;
        frontiers.reserve(meta.width * meta.height / 10);
        for (int y = 1; y < static_cast<int>(meta.height) - 1; ++y)
        {
            for (int x = 1; x < static_cast<int>(meta.width) - 1; ++x)
            {
                if (!IsFree(static_grid, meta, x, y))
                {
                    continue;
                }
                bool has_unknown = false;
                for (int dy = -1; dy <= 1 && !has_unknown; ++dy)
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0)
                        {
                            continue;
                        }
                        if (IsUnknown(static_grid, meta, x + dx, y + dy))
                        {
                            has_unknown = true;
                            break;
                        }
                    }
                }
                if (has_unknown)
                {
                    frontiers.push_back(Index(meta, x, y));
                }
            }
        }
        return frontiers;
    }

    std::vector<Cluster> ClusterFrontiers(const std::vector<int>& frontier_cells, const GridMeta& meta)
    {
        std::vector<Cluster> clusters;
        if (frontier_cells.empty())
        {
            return clusters;
        }

        std::vector<uint8_t> frontier_mask(meta.width * meta.height, 0);
        for (int idx : frontier_cells)
        {
            if (idx >= 0 && idx < static_cast<int>(frontier_mask.size()))
            {
                frontier_mask[idx] = 1;
            }
        }

        std::vector<uint8_t> visited(meta.width * meta.height, 0);
        std::queue<int> q;
        const int dirs[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

        for (int idx : frontier_cells)
        {
            if (visited[idx])
            {
                continue;
            }
            visited[idx] = 1;
            Cluster cluster;
            q.push(idx);
            while (!q.empty())
            {
                int cur = q.front();
                q.pop();
                cluster.cells.push_back(cur);

                int cx = cur % static_cast<int>(meta.width);
                int cy = cur / static_cast<int>(meta.width);

                for (const auto& d : dirs)
                {
                    int nx = cx + d[0];
                    int ny = cy + d[1];
                    if (!InBounds(meta, nx, ny))
                    {
                        continue;
                    }
                    int nidx = Index(meta, nx, ny);
                    if (frontier_mask[nidx] && !visited[nidx])
                    {
                        visited[nidx] = 1;
                        q.push(nidx);
                    }
                }
            }
            if (static_cast<int>(cluster.cells.size()) >= min_cluster_cells_)
            {
                double sum_x = 0.0;
                double sum_y = 0.0;
                for (int cell : cluster.cells)
                {
                    int gx = cell % static_cast<int>(meta.width);
                    int gy = cell / static_cast<int>(meta.width);
                    geometry_msgs::Point p = GridToWorld(meta, gx, gy);
                    sum_x += p.x;
                    sum_y += p.y;
                }
                cluster.centroid_x = sum_x / static_cast<double>(cluster.cells.size());
                cluster.centroid_y = sum_y / static_cast<double>(cluster.cells.size());
                clusters.push_back(cluster);
            }
        }
        return clusters;
    }

    void AssignClusterIds(std::vector<Cluster>& clusters)
    {
        std::unordered_map<int, bool> used_prev;
        for (const auto& prev : prev_clusters_)
        {
            used_prev[prev.first] = false;
        }

        for (auto& cluster : clusters)
        {
            int best_id = -1;
            double best_dist = cluster_match_dist_;
            for (const auto& prev : prev_clusters_)
            {
                if (used_prev[prev.first])
                {
                    continue;
                }
                double dx = cluster.centroid_x - prev.second.first;
                double dy = cluster.centroid_y - prev.second.second;
                double dist = std::hypot(dx, dy);
                if (dist <= best_dist)
                {
                    best_dist = dist;
                    best_id = prev.first;
                }
            }
            if (best_id >= 0)
            {
                cluster.id = best_id;
                used_prev[best_id] = true;
            }
            else
            {
                cluster.id = next_cluster_id_++;
            }
        }

        prev_clusters_.clear();
        for (const auto& cluster : clusters)
        {
            prev_clusters_[cluster.id] = std::make_pair(cluster.centroid_x, cluster.centroid_y);
        }
    }

    bool IsClusterInCooldown(int cluster_id, const ros::Time& now) const
    {
        auto it = cluster_cooldown_until_.find(cluster_id);
        if (it == cluster_cooldown_until_.end())
        {
            return false;
        }
        return now < it->second;
    }

    void SetClusterCooldown(int cluster_id, const ros::Time& now)
    {
        cluster_cooldown_until_[cluster_id] = now + ros::Duration(cooldown_duration_);
        cluster_fail_counts_.erase(cluster_id);
    }

    void SetClusterFail(int cluster_id, const ros::Time& now)
    {
        // 如果是长期失败（需要更长时间冷却）
        cluster_cooldown_until_[cluster_id] = now + ros::Duration(fail_cooldown_duration_);
        cluster_fail_counts_.erase(cluster_id);
    }

    void ResetClusterFail(int cluster_id)
    {
        cluster_fail_counts_.erase(cluster_id);
    }

    void MarkClusterFailed(int cluster_id, const ros::Time& now)
    {
        int& count = cluster_fail_counts_[cluster_id];
        ++count;
        if (count >= cluster_fail_limit_)
        {
            SetClusterFail(cluster_id, now);
            cluster_fail_counts_.erase(cluster_id);
        }
    }

    bool ComputeStance(const Cluster& cluster,
                       const GridMeta& meta,
                       const nav_msgs::OccupancyGrid& costmap,
                       const nav_msgs::OccupancyGrid& static_grid,
                       const nav_msgs::OccupancyGrid& dyn_grid,
                       double robot_yaw,
                       geometry_msgs::Point& stance) const
    {
        // 优先搜索前方角度，减少大幅度旋转
        std::vector<double> angle_offsets;
        const double step = stance_angle_step_deg_ * M_PI / 180.0;
        
        // 构建角度偏移列表，优先搜索小角度偏移（前方）
        angle_offsets.push_back(0.0);
        for (int i = 1; i < 24; ++i)
        {
            double angle_off = i * step;
            if (angle_off > M_PI)
            {
                break;
            }
            // 交替添加正负角度，但优先小角度
            angle_offsets.push_back(angle_off);
            angle_offsets.push_back(-angle_off);
        }

        int total_checked = 0;
        int out_of_bounds = 0;
        int unknown_cells = 0;
        int lethal_cells = 0;
        int dyn_blocked = 0;

        for (double r = r_min_; r <= r_max_ + 1e-3; r += r_step_)
        {
            for (double off : angle_offsets)
            {
                ++total_checked;
                double ang = NormalizeAngle(robot_yaw + off);
                double wx = cluster.centroid_x + r * std::cos(ang);
                double wy = cluster.centroid_y + r * std::sin(ang);

                int gx = 0;
                int gy = 0;
                if (!WorldToGrid(meta, wx, wy, gx, gy))
                {
                    ++out_of_bounds;
                    continue;
                }
                if (IsUnknown(static_grid, meta, gx, gy))
                {
                    ++unknown_cells;
                    continue;
                }
                if (IsLethal(costmap, meta, gx, gy))
                {
                    ++lethal_cells;
                    continue;
                }
                if (!CheckDynamicAround(dyn_grid, meta, gx, gy, goal_dyn_check_radius_))
                {
                    ++dyn_blocked;
                    continue;
                }
                stance = GridToWorld(meta, gx, gy);
                return true;
            }
        }
        
        // 调试日志：记录失败原因
        if (total_checked > 0)
        {
            std::cout << "[ComputeStance] FAILED for cluster at (" << cluster.centroid_x << ", " << cluster.centroid_y << ")\n"
                      << "  checked=" << total_checked
                      << " out_of_bounds=" << out_of_bounds
                      << " unknown=" << unknown_cells
                      << " lethal=" << lethal_cells
                      << " dyn_blocked=" << dyn_blocked << std::endl;
        }
        return false;
    }

    bool CheckDynamicAround(const nav_msgs::OccupancyGrid& dyn_grid, const GridMeta& meta, int gx, int gy, double radius) const
    {
        if (!HasValidData(dyn_grid))
        {
            return true;
        }
        int cells = static_cast<int>(std::ceil(radius / meta.resolution));
        double max_dyn = 0.0;
        for (int dy = -cells; dy <= cells; ++dy)
        {
            for (int dx = -cells; dx <= cells; ++dx)
            {
                int nx = gx + dx;
                int ny = gy + dy;
                if (!InBounds(meta, nx, ny))
                {
                    continue;
                }
                double dist = std::hypot(dx * meta.resolution, dy * meta.resolution);
                if (dist > radius)
                {
                    continue;
                }
                max_dyn = std::max(max_dyn, GetDynProb(dyn_grid, meta, nx, ny));
                if (max_dyn >= dyn_block_th_)
                {
                    return false;
                }
            }
        }
        return true;
    }

    double ComputeCheapIG(const GridMeta& meta, const nav_msgs::OccupancyGrid& static_grid, const geometry_msgs::Point& stance) const
    {
        int gx = 0;
        int gy = 0;
        if (!WorldToGrid(meta, stance.x, stance.y, gx, gy))
        {
            return 0.0;
        }
        int cells = static_cast<int>(std::ceil(r_gain_ / meta.resolution));
        int unknown_count = 0;
        for (int dy = -cells; dy <= cells; ++dy)
        {
            for (int dx = -cells; dx <= cells; ++dx)
            {
                int nx = gx + dx;
                int ny = gy + dy;
                if (!InBounds(meta, nx, ny))
                {
                    continue;
                }
                double dist = std::hypot(dx * meta.resolution, dy * meta.resolution);
                if (dist > r_gain_)
                {
                    continue;
                }
                if (IsUnknown(static_grid, meta, nx, ny))
                {
                    ++unknown_count;
                }
            }
        }
        return static_cast<double>(unknown_count) * meta.resolution * meta.resolution;
    }

    double ComputeRefinedIG(const GridMeta& meta, const nav_msgs::OccupancyGrid& static_grid, const nav_msgs::OccupancyGrid& costmap,
                             const geometry_msgs::Point& stance) const
    {
        int gx = 0;
        int gy = 0;
        if (!WorldToGrid(meta, stance.x, stance.y, gx, gy))
        {
            return 0.0;
        }
        double count = 0.0;
        double step = ig_angle_step_deg_ * M_PI / 180.0;
        int ray_count = static_cast<int>(std::ceil(2.0 * M_PI / step));
        for (int i = 0; i < ray_count; ++i)
        {
            double ang = i * step;
            for (double r = meta.resolution; r <= r_ig_; r += meta.resolution)
            {
                double wx = stance.x + r * std::cos(ang);
                double wy = stance.y + r * std::sin(ang);
                int rx = 0;
                int ry = 0;
                if (!WorldToGrid(meta, wx, wy, rx, ry))
                {
                    break;
                }
                if (IsLethal(costmap, meta, rx, ry))
                {
                    break;
                }
                if (IsUnknown(static_grid, meta, rx, ry))
                {
                    count += 1.0;
                    break;
                }
            }
        }
        return count;
    }

    // 计算自由空间质量：评估观测点周围的自由空间大小
    // 方法：统计周围指定半径内的自由单元格数量，并计算到最近障碍物的距离
    double ComputeFreeSpaceQuality(const GridMeta& meta,
                                   const nav_msgs::OccupancyGrid& costmap,
                                   const geometry_msgs::Point& stance) const
    {
        int gx = 0, gy = 0;
        if (!WorldToGrid(meta, stance.x, stance.y, gx, gy))
        {
            return 0.0;
        }

        // 如果stance位置本身是障碍物，返回0
        if (IsLethal(costmap, meta, gx, gy))
        {
            return 0.0;
        }

        // 方法1: 计算到最近障碍物的最小距离（clearance）
        double min_obstacle_dist = std::numeric_limits<double>::infinity();

        // 方法2: 统计周围自由空间面积
        int free_cells = 0;
        const int cells = static_cast<int>(std::ceil(free_space_check_radius_ / meta.resolution));

        for (int dy = -cells; dy <= cells; ++dy)
        {
            for (int dx = -cells; dx <= cells; ++dx)
            {
                int nx = gx + dx;
                int ny = gy + dy;
                if (!InBounds(meta, nx, ny))
                {
                    continue;
                }

                double dist = std::hypot(dx * meta.resolution, dy * meta.resolution);
                if (dist > free_space_check_radius_)
                {
                    continue;
                }

                // 统计自由单元格
                if (!IsLethal(costmap, meta, nx, ny))
                {
                    ++free_cells;
                }
                else
                {
                    // 更新最小障碍物距离
                    min_obstacle_dist = std::min(min_obstacle_dist, dist);
                }
            }
        }

        // 如果周围没有障碍物，使用检查半径作为clearance
        if (std::isinf(min_obstacle_dist))
        {
            min_obstacle_dist = free_space_check_radius_;
        }

        // 组合评分：自由空间面积 + 间隙奖励
        // free_area: 自由单元格数量 * 分辨率^2 = 实际面积 (m^2)
        double free_area = free_cells * meta.resolution * meta.resolution;

        // clearance_bonus: 距离障碍物越远越好，但使用平方根降低权重
        double clearance_bonus = std::sqrt(min_obstacle_dist);

        // 最终评分 = 自由面积 + 间隙奖励
        // 如果clearance小于阈值，严厉惩罚
        if (min_obstacle_dist < min_free_space_clearance_)
        {
            return 0.0;  // 拒绝过于狭窄的位置
        }

        return free_area + clearance_bonus;
    }

    double ComputePathCurvature(const std::vector<geometry_msgs::Point>& path_world) const
    {
        if (path_world.size() < 3)
        {
            return 0.0;
        }
        double curvature = 0.0;
        double prev_heading = std::atan2(path_world[1].y - path_world[0].y,
                                         path_world[1].x - path_world[0].x);
        for (size_t i = 2; i < path_world.size(); ++i)
        {
            double heading = std::atan2(path_world[i].y - path_world[i - 1].y,
                                        path_world[i].x - path_world[i - 1].x);
            curvature += std::abs(NormalizeAngle(heading - prev_heading));
            prev_heading = heading;
        }
        return curvature;
    }

    bool EvaluateGoalSafety(const GridMeta& meta,
                        const nav_msgs::OccupancyGrid& costmap,
                        const nav_msgs::OccupancyGrid& static_grid,
                        const geometry_msgs::Point& goal,
                        double& free_ratio,
                        double& lethal_ratio,
                        double& unknown_ratio,
                        bool& edge_ok) const
    {
        free_ratio = 0.0;
        lethal_ratio = 0.0;
        unknown_ratio = 0.0;
        edge_ok = false;

        int gx = 0, gy = 0;
        if (!WorldToGrid(meta, goal.x, goal.y, gx, gy))
            return false;

        const int margin_cells = std::max(1, static_cast<int>(std::ceil(goal_edge_margin_ / meta.resolution)));
        edge_ok = gx >= margin_cells && gy >= margin_cells &&
                gx < static_cast<int>(meta.width) - margin_cells &&
                gy < static_cast<int>(meta.height) - margin_cells;
        if (!edge_ok)
            return false;

        const int radius_cells = std::max(1, static_cast<int>(std::ceil(goal_safety_radius_ / meta.resolution)));

        int total = 0;
        int traversable_known = 0; // ✅ 已知且非lethal（包含inflation cost）
        int lethal_count = 0;
        int unknown_count = 0;

        for (int dy = -radius_cells; dy <= radius_cells; ++dy)
        {
            for (int dx = -radius_cells; dx <= radius_cells; ++dx)
            {
                if (dx * dx + dy * dy > radius_cells * radius_cells)
                    continue;

                const int x = gx + dx;
                const int y = gy + dy;
                if (!InBounds(meta, x, y))
                    continue;

                ++total;

                if (IsLethal(costmap, meta, x, y))
                {
                    ++lethal_count;
                    continue;
                }

                if (IsUnknown(static_grid, meta, x, y))
                {
                    ++unknown_count;
                    continue;
                }

                // ✅ 非lethal 且 非unknown，一律算可用
                ++traversable_known;
            }
        }

    if (total <= 0)
        return false;

    lethal_ratio = static_cast<double>(lethal_count) / static_cast<double>(total);
    unknown_ratio = static_cast<double>(unknown_count) / static_cast<double>(total);
    free_ratio = static_cast<double>(traversable_known) / static_cast<double>(total);

    return free_ratio >= goal_free_ratio_min_ &&
           lethal_ratio <= goal_lethal_ratio_max_ &&
           unknown_ratio <= goal_unknown_ratio_max_;
}


    bool LineOfSight(const nav_msgs::OccupancyGrid& costmap, const GridMeta& meta, int x0, int y0, int x1, int y1) const
    {
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        int x = x0;
        int y = y0;
        while (true)
        {
            if (IsLethal(costmap, meta, x, y))
            {
                return false;
            }
            if (x == x1 && y == y1)
            {
                break;
            }
            int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y += sy;
            }
        }
        return true;
    }

    bool ThetaStarPlan(const nav_msgs::OccupancyGrid& costmap,
                       const GridMeta& meta,
                       const geometry_msgs::Point& start,
                       const geometry_msgs::Point& goal,
                       std::vector<geometry_msgs::Point>& path_world) const
    {
        int sx = 0;
        int sy = 0;
        int gx = 0;
        int gy = 0;
        if (!WorldToGrid(meta, start.x, start.y, sx, sy) || !WorldToGrid(meta, goal.x, goal.y, gx, gy))
        {
            return false;
        }
        if (IsLethal(costmap, meta, gx, gy))
        {
            return false;
        }

        const int total = static_cast<int>(meta.width * meta.height);
        std::vector<double> g_score(total, std::numeric_limits<double>::infinity());
        std::vector<int> parent(total, -1);
        std::vector<uint8_t> closed(total, 0);

        auto idx = [&](int x, int y) { return Index(meta, x, y); };

        struct Node
        {
            int idx;
            double f;
        };
        auto cmp = [](const Node& a, const Node& b) { return a.f > b.f; };
        std::priority_queue<Node, std::vector<Node>, decltype(cmp)> open(cmp);

        int sidx = idx(sx, sy);
        int gidx = idx(gx, gy);
        g_score[sidx] = 0.0;
        parent[sidx] = sidx;
        double h = std::hypot(gx - sx, gy - sy) * meta.resolution;
        open.push({sidx, h});

        const int dirs[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

        while (!open.empty())
        {
            Node node = open.top();
            open.pop();
            int current = node.idx;
            if (closed[current])
            {
                continue;
            }
            closed[current] = 1;
            if (current == gidx)
            {
                break;
            }

            int cx = current % static_cast<int>(meta.width);
            int cy = current / static_cast<int>(meta.width);

            for (const auto& d : dirs)
            {
                int nx = cx + d[0];
                int ny = cy + d[1];
                if (!InBounds(meta, nx, ny))
                {
                    continue;
                }
                int nidx = idx(nx, ny);
                if (closed[nidx])
                {
                    continue;
                }
                if (IsLethal(costmap, meta, nx, ny))
                {
                    continue;
                }

                int parent_idx = parent[current];
                int px = parent_idx % static_cast<int>(meta.width);
                int py = parent_idx / static_cast<int>(meta.width);
                double tentative_g = std::numeric_limits<double>::infinity();
                int best_parent = current;

                if (parent_idx >= 0 && LineOfSight(costmap, meta, px, py, nx, ny))
                {
                    double dist = std::hypot(nx - px, ny - py) * meta.resolution;
                    tentative_g = g_score[parent_idx] + dist;
                    best_parent = parent_idx;
                }
                else
                {
                    double dist = std::hypot(nx - cx, ny - cy) * meta.resolution;
                    tentative_g = g_score[current] + dist;
                    best_parent = current;
                }

                if (tentative_g < g_score[nidx])
                {
                    g_score[nidx] = tentative_g;
                    parent[nidx] = best_parent;
                    double fh = tentative_g + std::hypot(gx - nx, gy - ny) * meta.resolution;
                    open.push({nidx, fh});
                }
            }
        }

        if (parent[gidx] < 0)
        {
            return false;
        }

        std::vector<int> path_idx;
        int cur = gidx;
        path_idx.push_back(cur);
        while (cur != sidx)
        {
            int p = parent[cur];
            if (p == cur || p < 0)
            {
                break;
            }
            cur = p;
            path_idx.push_back(cur);
        }

        std::reverse(path_idx.begin(), path_idx.end());
        path_world.clear();
        path_world.reserve(path_idx.size());
        for (int pid : path_idx)
        {
            int px = pid % static_cast<int>(meta.width);
            int py = pid / static_cast<int>(meta.width);
            path_world.push_back(GridToWorld(meta, px, py));
        }
        return !path_world.empty();
    }

    bool CheckPathConstraints(const GridMeta& meta,
                              const nav_msgs::OccupancyGrid& static_grid,
                              const nav_msgs::OccupancyGrid& dyn_grid,
                              const std::vector<geometry_msgs::Point>& path,
                              double& path_length,
                              double& dyn_risk,
                              double& unk_ratio,
                              double& max_unk_run,
                              double& unk_total) const
    {
        if (path.size() < 2)
        {
            return false;
        }
        path_length = 0.0;
        dyn_risk = 0.0;
        unk_ratio = 0.0;
        max_unk_run = 0.0;
        unk_total = 0.0;

        double current_unk_run = 0.0;
        for (size_t i = 1; i < path.size(); ++i)
        {
            const auto& p0 = path[i - 1];
            const auto& p1 = path[i];
            double seg_len = std::hypot(p1.x - p0.x, p1.y - p0.y);
            if (seg_len <= 1e-6)
            {
                continue;
            }
            int samples = std::max(1, static_cast<int>(std::ceil(seg_len / meta.resolution)));
            for (int s = 0; s <= samples; ++s)
            {
                double t = static_cast<double>(s) / static_cast<double>(samples);
                double wx = p0.x + (p1.x - p0.x) * t;
                double wy = p0.y + (p1.y - p0.y) * t;
                int gx = 0;
                int gy = 0;
                if (!WorldToGrid(meta, wx, wy, gx, gy))
                {
                    continue;
                }
                bool unknown = IsUnknown(static_grid, meta, gx, gy);
                double ds = seg_len / static_cast<double>(samples);
                if (unknown)
                {
                    unk_total += ds;
                    current_unk_run += ds;
                    max_unk_run = std::max(max_unk_run, current_unk_run);
                }
                else
                {
                    current_unk_run = 0.0;
                }
                if (HasValidData(dyn_grid))
                {
                    dyn_risk += GetDynProb(dyn_grid, meta, gx, gy) * ds;
                }
            }
            path_length += seg_len;
        }

        if (path_length <= 0.0)
        {
            return false;
        }
        unk_ratio = unk_total / path_length;
        if (unk_ratio > unknown_ratio_max_)
        {
            return false;
        }
        if (max_unk_run > max_unk_run_)
        {
            return false;
        }
        if (unknown_total_max_ > 0.0 && unk_total > unknown_total_max_)
        {
            return false;
        }
        return true;
    }

    void PublishMarkers(const ros::Time& now,
                        const GridMeta& meta,
                        const std::vector<int>& frontier_cells,
                        const std::vector<Cluster>& clusters)
    {
        visualization_msgs::MarkerArray frontier_points;
        visualization_msgs::MarkerArray frontier_clusters;
        visualization_msgs::MarkerArray cluster_scores;

        visualization_msgs::Marker clear_marker;
        clear_marker.action = visualization_msgs::Marker::DELETEALL;
        frontier_points.markers.push_back(clear_marker);
        frontier_clusters.markers.push_back(clear_marker);
        cluster_scores.markers.push_back(clear_marker);

        visualization_msgs::Marker points_marker;
        points_marker.header.frame_id = map_frame_;
        points_marker.header.stamp = now;
        points_marker.ns = "frontier_points";
        points_marker.id = 0;
        points_marker.type = visualization_msgs::Marker::POINTS;
        points_marker.action = visualization_msgs::Marker::ADD;
        points_marker.scale.x = 0.12;
        points_marker.scale.y = 0.12;
        points_marker.color.r = 0.2f;
        points_marker.color.g = 1.0f;
        points_marker.color.b = 0.2f;
        points_marker.color.a = 0.9f;

        for (int idx : frontier_cells)
        {
            int gx = idx % static_cast<int>(meta.width);
            int gy = idx / static_cast<int>(meta.width);
            points_marker.points.push_back(GridToWorld(meta, gx, gy));
        }
        frontier_points.markers.push_back(points_marker);

        int marker_id = 0;
        for (const auto& cluster : clusters)
        {
            visualization_msgs::Marker centroid_marker;
            centroid_marker.header.frame_id = map_frame_;
            centroid_marker.header.stamp = now;
            centroid_marker.ns = "frontier_clusters";
            centroid_marker.id = marker_id++;
            centroid_marker.type = visualization_msgs::Marker::SPHERE;
            centroid_marker.action = visualization_msgs::Marker::ADD;
            centroid_marker.scale.x = 0.25;
            centroid_marker.scale.y = 0.25;
            centroid_marker.scale.z = 0.25;
            centroid_marker.color.r = 1.0f;
            centroid_marker.color.g = 0.8f;
            centroid_marker.color.b = 0.2f;
            centroid_marker.color.a = 0.9f;
            centroid_marker.pose.position.x = cluster.centroid_x;
            centroid_marker.pose.position.y = cluster.centroid_y;
            centroid_marker.pose.position.z = 0.15;
            frontier_clusters.markers.push_back(centroid_marker);

            visualization_msgs::Marker text_marker;
            text_marker.header.frame_id = map_frame_;
            text_marker.header.stamp = now;
            text_marker.ns = "frontier_clusters_text";
            text_marker.id = marker_id++;
            text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            text_marker.action = visualization_msgs::Marker::ADD;
            text_marker.pose.position.x = cluster.centroid_x;
            text_marker.pose.position.y = cluster.centroid_y;
            text_marker.pose.position.z = 0.5;
            text_marker.scale.z = 0.35;
            text_marker.color.r = 0.2f;
            text_marker.color.g = 0.8f;
            text_marker.color.b = 1.0f;
            text_marker.color.a = 1.0f;
            text_marker.text = "ID:" + std::to_string(cluster.id) + " size:" + std::to_string(cluster.cells.size());
            frontier_clusters.markers.push_back(text_marker);

            visualization_msgs::Marker score_marker = text_marker;
            score_marker.ns = "cluster_scores";
            score_marker.id = marker_id++;
            score_marker.pose.position.z = 0.8;
            score_marker.text = "U:" + FormatDouble(cluster.utility) + " IG:" + FormatDouble(cluster.refined_ig);
            cluster_scores.markers.push_back(score_marker);
        }

        frontier_points_pub_.publish(frontier_points);
        frontier_clusters_pub_.publish(frontier_clusters);
        cluster_scores_pub_.publish(cluster_scores);
    }

    static std::string FormatDouble(double v)
    {
        if (!std::isfinite(v))
        {
            return "nan";
        }
        char buffer[32];
        std::snprintf(buffer, sizeof(buffer), "%.2f", v);
        return std::string(buffer);
    }

    void ResetStats()
    {
        stats_ = DebugStats{};
    }

    std::string StatsToString() const
    {
        std::ostringstream ss;
        ss << "[ydm_frontier_explorer] cycles=" << stats_.cycles
           << " frontiers=" << stats_.frontiers
           << " clusters=" << stats_.clusters
           << " valid=" << stats_.valid_clusters
           << " no_grid=" << stats_.no_grid
           << " no_tf=" << stats_.no_tf
           << " no_frontiers=" << stats_.no_frontiers
           << " no_clusters=" << stats_.no_clusters
           << " all_cooldown=" << stats_.all_cooldown
           << " no_stance=" << stats_.no_valid_stance
           << " plan_attempts=" << stats_.plan_attempts
           << " plan_fail=" << stats_.plan_fail
           << " constraint_fail=" << stats_.constraint_fail
           << " lock_skip=" << stats_.lock_active_skipped
           << " best_missing=" << stats_.best_missing
           << " reuse=" << stats_.reuse_plan
           << " publish=" << stats_.publish_new
           << " goal_reached=" << stats_.goal_reached
           << " hold=" << stats_.hysteresis_hold
           << " region_sw=" << stats_.region_switches
           << " queue_ref=" << stats_.queue_refreshes;
        return ss.str();
    }

    void LogStatsIfDue(const ros::Time& now)
    {
        if ((now - last_stats_print_).toSec() < 1.0)
        {
            return;
        }
        last_stats_print_ = now;
        ROS_INFO_STREAM(StatsToString());
        ResetStats();
    }

    // ========================================
    // 区域优先探索：Frontier 变化率检测
    // ========================================
    double EvaluateFrontierChangeRatio(const std::vector<Cluster>& current_clusters)
    {
        if (last_snapshot_.cluster_ids.empty())
        {
            return 1.0;  // 首次运行，认为 100% 变化
        }

        int changed_count = 0;
        int total_count = std::max(1, static_cast<int>(last_snapshot_.cluster_ids.size()));

        // 统计消失的 cluster
        for (int old_id : last_snapshot_.cluster_ids)
        {
            bool found = false;
            for (const auto& cluster : current_clusters)
            {
                if (cluster.id == old_id)
                {
                    // 检查质心是否移动显著
                    auto it = last_snapshot_.cluster_centroids.find(old_id);
                    if (it != last_snapshot_.cluster_centroids.end())
                    {
                        double dist = std::hypot(
                            cluster.centroid_x - it->second.x,
                            cluster.centroid_y - it->second.y);
                        if (dist > cluster_match_dist_)
                        {
                            ++changed_count;
                        }
                    }
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                ++changed_count;  // Cluster 消失
            }
        }

        // 统计新增的 cluster
        for (const auto& cluster : current_clusters)
        {
            if (last_snapshot_.cluster_ids.find(cluster.id) == last_snapshot_.cluster_ids.end())
            {
                ++changed_count;
            }
        }

        return static_cast<double>(changed_count) / static_cast<double>(total_count);
    }

    void UpdateFrontierSnapshot(const std::vector<Cluster>& clusters)
    {
        last_snapshot_ = current_snapshot_;

        current_snapshot_.stamp = ros::Time::now();
        current_snapshot_.total_clusters = static_cast<int>(clusters.size());
        current_snapshot_.cluster_ids.clear();
        current_snapshot_.cluster_centroids.clear();

        for (const auto& cluster : clusters)
        {
            current_snapshot_.cluster_ids.insert(cluster.id);
            geometry_msgs::Point p;
            p.x = cluster.centroid_x;
            p.y = cluster.centroid_y;
            p.z = 0.0;
            current_snapshot_.cluster_centroids[cluster.id] = p;
        }
    }

    // ========================================
    // 区域优先探索：区域管理
    // ========================================
    ExplorationRegion CreateRegion(const Cluster& anchor, const std::vector<Cluster>& all_clusters)
    {
        ExplorationRegion region;
        region.region_id = next_region_id_++;
        region.center.x = anchor.centroid_x;
        region.center.y = anchor.centroid_y;
        region.center.z = 0.0;
        region.radius = region_radius_;
        region.is_active = true;

        // 找到区域半径内的所有 cluster
        for (const auto& cluster : all_clusters)
        {
            double dist = std::hypot(
                cluster.centroid_x - region.center.x,
                cluster.centroid_y - region.center.y);
            if (dist <= region.radius)
            {
                region.cluster_ids.push_back(cluster.id);
            }
        }

        region.total_clusters = static_cast<int>(region.cluster_ids.size());
        region.visited_clusters = 0;

        ROS_INFO("[FrontierExplorer] Created Region %d at (%.2f, %.2f) with %d clusters",
                 region.region_id, region.center.x, region.center.y, region.total_clusters);

        return region;
    }

    bool IsRegionComplete(const ExplorationRegion& region, const std::vector<Cluster>& valid_clusters)
    {
        if (!region.is_active || region.cluster_ids.empty())
        {
            return true;
        }

        // 统计区域内还有多少有效 cluster（未访问/未冷却）
        int remaining = 0;
        for (int cluster_id : region.cluster_ids)
        {
            for (const auto& cluster : valid_clusters)
            {
                if (cluster.id == cluster_id)
                {
                    ++remaining;
                    break;
                }
            }
        }

        if (region.total_clusters <= 0)
        {
            return true;
        }

        double completion = 1.0 - (static_cast<double>(remaining) / static_cast<double>(region.total_clusters));
        return completion >= region_completion_threshold_;
    }

    std::vector<Cluster*> GetRegionClusters(const ExplorationRegion& region, std::vector<Cluster>& all_clusters)
    {
        std::vector<Cluster*> region_clusters;
        std::unordered_set<int> region_ids(region.cluster_ids.begin(), region.cluster_ids.end());

        for (auto& cluster : all_clusters)
        {
            if (region_ids.find(cluster.id) != region_ids.end())
            {
                region_clusters.push_back(&cluster);
            }
        }

        return region_clusters;
    }

    // ========================================
    // 区域优先探索：TSP 贪心排序
    // ========================================
    std::deque<int> ComputeGreedyTSPOrder(const geometry_msgs::Point& start_pos, const std::vector<Cluster*>& clusters)
    {
        std::deque<int> order;
        if (clusters.empty())
        {
            return order;
        }

        std::vector<bool> visited(clusters.size(), false);
        geometry_msgs::Point current = start_pos;

        for (size_t i = 0; i < clusters.size(); ++i)
        {
            double min_dist = std::numeric_limits<double>::infinity();
            int best_idx = -1;

            for (size_t j = 0; j < clusters.size(); ++j)
            {
                if (visited[j])
                {
                    continue;
                }
                double dist = std::hypot(
                    clusters[j]->centroid_x - current.x,
                    clusters[j]->centroid_y - current.y);
                if (dist < min_dist)
                {
                    min_dist = dist;
                    best_idx = static_cast<int>(j);
                }
            }

            if (best_idx >= 0)
            {
                visited[best_idx] = true;
                order.push_back(clusters[best_idx]->id);
                current.x = clusters[best_idx]->centroid_x;
                current.y = clusters[best_idx]->centroid_y;
            }
        }

        return order;
    }

    // ========================================
    // 区域优先探索：相关性衰减（可选）
    // ========================================
    void ApplyCorrelationDecay(std::vector<Cluster>& clusters, int visited_cluster_id)
    {
        if (!enable_correlation_decay_)
        {
            return;
        }

        // 找到已访问 cluster 的位置
        geometry_msgs::Point visited_pos;
        bool found = false;
        for (const auto& cluster : clusters)
        {
            if (cluster.id == visited_cluster_id)
            {
                visited_pos.x = cluster.centroid_x;
                visited_pos.y = cluster.centroid_y;
                found = true;
                break;
            }
        }

        if (!found)
        {
            // 从已访问记录中查找
            auto it = visited_cluster_ids_.find(visited_cluster_id);
            if (it == visited_cluster_ids_.end())
            {
                return;
            }
            // 使用 prev_clusters_ 中的位置
            auto pit = prev_clusters_.find(visited_cluster_id);
            if (pit != prev_clusters_.end())
            {
                visited_pos.x = pit->second.first;
                visited_pos.y = pit->second.second;
                found = true;
            }
        }

        if (!found)
        {
            return;
        }

        // 对邻近 cluster 应用效用衰减
        for (auto& cluster : clusters)
        {
            if (cluster.id == visited_cluster_id)
            {
                continue;
            }
            double dist = std::hypot(
                cluster.centroid_x - visited_pos.x,
                cluster.centroid_y - visited_pos.y);
            if (dist <= correlation_decay_radius_)
            {
                // 距离越近，衰减越大
                double decay = correlation_decay_factor_ * (1.0 - dist / correlation_decay_radius_);
                cluster.utility *= (1.0 - decay);
            }
        }
    }

    double ComputePathDynRisk(const GridMeta& meta, const nav_msgs::OccupancyGrid& dyn_grid, const nav_msgs::Path& path) const
    {
        if (!HasValidData(dyn_grid) || path.poses.size() < 2)
        {
            return 0.0;
        }
        double risk = 0.0;
        for (size_t i = 1; i < path.poses.size(); ++i)
        {
            const auto& p0 = path.poses[i - 1].pose.position;
            const auto& p1 = path.poses[i].pose.position;
            double seg_len = std::hypot(p1.x - p0.x, p1.y - p0.y);
            if (seg_len <= 1e-6)
            {
                continue;
            }
            int samples = std::max(1, static_cast<int>(std::ceil(seg_len / meta.resolution)));
            for (int s = 0; s <= samples; ++s)
            {
                double t = static_cast<double>(s) / static_cast<double>(samples);
                double wx = p0.x + (p1.x - p0.x) * t;
                double wy = p0.y + (p1.y - p0.y) * t;
                int gx = 0;
                int gy = 0;
                if (!WorldToGrid(meta, wx, wy, gx, gy))
                {
                    continue;
                }
                double ds = seg_len / static_cast<double>(samples);
                risk += GetDynProb(dyn_grid, meta, gx, gy) * ds;
            }
        }
        return risk;
    }

    double ComputeLethalCoverageRatio(const GridMeta& meta, const nav_msgs::OccupancyGrid& costmap, const nav_msgs::Path& path) const
    {
        if (!HasValidData(costmap) || path.poses.size() < 2)
        {
            return 0.0;
        }
        double lethal_samples = 0.0;
        double total_samples = 0.0;
        for (size_t i = 1; i < path.poses.size(); ++i)
        {
            const auto& p0 = path.poses[i - 1].pose.position;
            const auto& p1 = path.poses[i].pose.position;
            double seg_len = std::hypot(p1.x - p0.x, p1.y - p0.y);
            if (seg_len <= 1e-6)
            {
                continue;
            }
            int samples = std::max(1, static_cast<int>(std::ceil(seg_len / meta.resolution)));
            for (int s = 0; s <= samples; ++s)
            {
                double t = static_cast<double>(s) / static_cast<double>(samples);
                double wx = p0.x + (p1.x - p0.x) * t;
                double wy = p0.y + (p1.y - p0.y) * t;
                int gx = 0;
                int gy = 0;
                if (!WorldToGrid(meta, wx, wy, gx, gy))
                {
                    continue;
                }
                total_samples += 1.0;
                if (IsLethal(costmap, meta, gx, gy))
                {
                    lethal_samples += 1.0;
                }
            }
        }
        if (total_samples <= 1e-3)
        {
            return 0.0;
        }
        return lethal_samples / total_samples;
    }

    struct RrtNode
    {
        geometry_msgs::Point p;
        int parent = -1;
        double cost = 0.0;
    };

    bool RrtStarPlan(const nav_msgs::OccupancyGrid& costmap,
                     const GridMeta& meta,
                     const geometry_msgs::Point& start,
                     const geometry_msgs::Point& goal,
                     std::vector<geometry_msgs::Point>& path_world)
    {
        if (rrt_max_iters_ <= 0)
        {
            return false;
        }

        int gx = 0;
        int gy = 0;
        if (!WorldToGrid(meta, goal.x, goal.y, gx, gy) || IsLethal(costmap, meta, gx, gy))
        {
            return false;
        }

        std::uniform_real_distribution<double> dist_x(meta.origin_x, meta.origin_x + meta.width * meta.resolution);
        std::uniform_real_distribution<double> dist_y(meta.origin_y, meta.origin_y + meta.height * meta.resolution);
        std::uniform_real_distribution<double> dist01(0.0, 1.0);

        std::vector<RrtNode> nodes;
        nodes.reserve(static_cast<size_t>(rrt_max_iters_) + 1);
        nodes.push_back({start, 0, 0.0});

        int best_goal_idx = -1;
        double best_goal_cost = std::numeric_limits<double>::infinity();

        auto collision_free = [&](const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
            int ax = 0, ay = 0, bx = 0, by = 0;
            if (!WorldToGrid(meta, a.x, a.y, ax, ay) || !WorldToGrid(meta, b.x, b.y, bx, by))
            {
                return false;
            }
            return LineOfSight(costmap, meta, ax, ay, bx, by);
        };

        for (int iter = 0; iter < rrt_max_iters_; ++iter)
        {
            geometry_msgs::Point sample;
            if (dist01(rng_) < rrt_goal_bias_)
            {
                sample = goal;
            }
            else
            {
                sample.x = dist_x(rng_);
                sample.y = dist_y(rng_);
                sample.z = 0.0;
            }

            int sx = 0, sy = 0;
            if (!WorldToGrid(meta, sample.x, sample.y, sx, sy))
            {
                continue;
            }
            if (IsLethal(costmap, meta, sx, sy))
            {
                continue;
            }

            int nearest = 0;
            double nearest_dist = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < nodes.size(); ++i)
            {
                const auto& n = nodes[i];
                double d = std::hypot(sample.x - n.p.x, sample.y - n.p.y);
                if (d < nearest_dist)
                {
                    nearest_dist = d;
                    nearest = static_cast<int>(i);
                }
            }

            geometry_msgs::Point new_p;
            if (nearest_dist <= rrt_step_)
            {
                new_p = sample;
            }
            else
            {
                double theta = std::atan2(sample.y - nodes[nearest].p.y, sample.x - nodes[nearest].p.x);
                new_p.x = nodes[nearest].p.x + rrt_step_ * std::cos(theta);
                new_p.y = nodes[nearest].p.y + rrt_step_ * std::sin(theta);
                new_p.z = 0.0;
            }

            if (!collision_free(nodes[nearest].p, new_p))
            {
                continue;
            }

            int best_parent = nearest;
            double best_cost = nodes[nearest].cost + std::hypot(new_p.x - nodes[nearest].p.x, new_p.y - nodes[nearest].p.y);

            for (size_t i = 0; i < nodes.size(); ++i)
            {
                if (i == static_cast<size_t>(nearest))
                {
                    continue;
                }
                double d = std::hypot(new_p.x - nodes[i].p.x, new_p.y - nodes[i].p.y);
                if (d > rrt_rewire_radius_)
                {
                    continue;
                }
                if (!collision_free(nodes[i].p, new_p))
                {
                    continue;
                }
                double c = nodes[i].cost + d;
                if (c < best_cost)
                {
                    best_cost = c;
                    best_parent = static_cast<int>(i);
                }
            }

            nodes.push_back({new_p, best_parent, best_cost});
            int new_idx = static_cast<int>(nodes.size()) - 1;

            for (size_t i = 0; i < nodes.size() - 1; ++i)
            {
                double d = std::hypot(new_p.x - nodes[i].p.x, new_p.y - nodes[i].p.y);
                if (d > rrt_rewire_radius_)
                {
                    continue;
                }
                if (!collision_free(new_p, nodes[i].p))
                {
                    continue;
                }
                double c = nodes[new_idx].cost + d;
                if (c < nodes[i].cost)
                {
                    nodes[i].parent = new_idx;
                    nodes[i].cost = c;
                }
            }

            double d_goal = std::hypot(new_p.x - goal.x, new_p.y - goal.y);
            if (d_goal <= rrt_goal_radius_ && collision_free(new_p, goal))
            {
                double total_cost = nodes[new_idx].cost + d_goal;
                if (total_cost < best_goal_cost)
                {
                    best_goal_cost = total_cost;
                    best_goal_idx = new_idx;
                }
            }
        }

        if (best_goal_idx < 0)
        {
            return false;
        }

        std::vector<geometry_msgs::Point> reversed;
        reversed.push_back(goal);
        int cur = best_goal_idx;
        while (cur >= 0)
        {
            reversed.push_back(nodes[cur].p);
            if (nodes[cur].parent == cur || nodes[cur].parent < 0)
            {
                break;
            }
            cur = nodes[cur].parent;
        }

        std::reverse(reversed.begin(), reversed.end());
        path_world = reversed;
        
        // 路径平滑：移除冗余点并插入中间点，减少锯齿状路径
        if (enable_path_smoothing_ && path_world.size() > 2)
        {
            SmoothPath(costmap, meta, path_world);
        }
        
        return true;
    }
    
    void SmoothPath(const nav_msgs::OccupancyGrid& costmap,
                    const GridMeta& meta,
                    std::vector<geometry_msgs::Point>& path) const
    {
        if (path.size() < 3)
        {
            return;
        }
        
        for (int iter = 0; iter < path_smooth_iterations_; ++iter)
        {
            std::vector<geometry_msgs::Point> smoothed;
            smoothed.reserve(path.size());
            smoothed.push_back(path.front());
            
            for (size_t i = 1; i < path.size() - 1; ++i)
            {
                // 简单的中点平滑
                geometry_msgs::Point p_smooth;
                p_smooth.x = 0.25 * path[i-1].x + 0.5 * path[i].x + 0.25 * path[i+1].x;
                p_smooth.y = 0.25 * path[i-1].y + 0.5 * path[i].y + 0.25 * path[i+1].y;
                p_smooth.z = 0.0;
                
                // 检查平滑后的点是否安全
                int gx = 0;
                int gy = 0;
                if (WorldToGrid(meta, p_smooth.x, p_smooth.y, gx, gy) && 
                    !IsLethal(costmap, meta, gx, gy))
                {
                    smoothed.push_back(p_smooth);
                }
                else
                {
                    smoothed.push_back(path[i]);
                }
            }
            
            smoothed.push_back(path.back());
            path = smoothed;
        }
    }

    void OnPublishTimer(const ros::TimerEvent&)
    {
        ros::Time now = ros::Time::now();
        ++stats_.cycles;
        nav_msgs::OccupancyGrid costmap;
        nav_msgs::OccupancyGrid static_grid;
        nav_msgs::OccupancyGrid dyn_grid;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            costmap = global_costmap_;
            static_grid = global_static_;
            dyn_grid = global_dyn_;
        }

        if (!HasValidData(costmap) || !HasValidData(static_grid))
        {
            ++stats_.no_grid;
            LogStatsIfDue(now);
            return;
        }

        geometry_msgs::PoseStamped robot_pose;
        if (!GetRobotPose(robot_pose))
        {
            ++stats_.no_tf;
            LogStatsIfDue(now);
            return;
        }

        GridMeta meta = GetGridMeta(costmap);
        std::vector<int> frontiers = DetectFrontiers(static_grid, meta);
        std::vector<Cluster> clusters = ClusterFrontiers(frontiers, meta);
        AssignClusterIds(clusters);
        stats_.frontiers = static_cast<int>(frontiers.size());
        stats_.clusters = static_cast<int>(clusters.size());
        if (frontiers.empty())
        {
            ++stats_.no_frontiers;
        }
        if (clusters.empty())
        {
            ++stats_.no_clusters;
        }

        const double robot_yaw = GetYaw(robot_pose.pose.orientation);

        std::vector<Cluster> valid_clusters;
        valid_clusters.reserve(clusters.size());
        int cooldown_skipped = 0;
        for (auto& cluster : clusters)
        {
            if (IsClusterInCooldown(cluster.id, now))
            {
                ++cooldown_skipped;
                continue;
            }
            geometry_msgs::Point stance;
            if (!ComputeStance(cluster, meta, costmap, static_grid, dyn_grid, robot_yaw, stance))
            {
                continue;
            }
            cluster.stance = stance;
            cluster.has_stance = true;
            cluster.cheap_score = ComputeCheapIG(meta, static_grid, stance);
            valid_clusters.push_back(cluster);
        }
        stats_.valid_clusters = static_cast<int>(valid_clusters.size());
        if (!clusters.empty() && valid_clusters.empty())
        {
            if (cooldown_skipped == static_cast<int>(clusters.size()))
            {
                ++stats_.all_cooldown;
                std::cout << "[Frontier] ALL " << clusters.size() << " clusters in cooldown!" << std::endl;
            }
            else
            {
                ++stats_.no_valid_stance;
                std::cout << "[Frontier] NO valid stance found! clusters=" << clusters.size() 
                          << " cooldown_skipped=" << cooldown_skipped << std::endl;
            }
        }

        PublishMarkers(now, meta, frontiers, valid_clusters);

        bool current_in_clusters = false;
        for (const auto& cluster : valid_clusters)
        {
            if (cluster.id == current_target_id_)
            {
                current_in_clusters = true;
                break;
            }
        }

        if (valid_clusters.empty())
        {
            std::cout << "[Frontier] No valid clusters! frontiers=" << frontiers.size() 
                      << " clusters=" << clusters.size() << " robot_yaw=" << robot_yaw << std::endl;
            LogStatsIfDue(now);
            return;
        }
        
        std::cout << "[Frontier] Processing " << valid_clusters.size() << " valid clusters" << std::endl;

        bool should_replan = false;
        if (last_selected_plan_.poses.empty())
        {
            should_replan = true;
        }

        if (current_target_id_ >= 0 && !current_in_clusters)
        {
            should_replan = true;
        }

        if (teb_fail_count_ >= fail_count_threshold_)
        {
            should_replan = true;
        }

        if (!last_selected_plan_.poses.empty())
        {
            double lethal_ratio = ComputeLethalCoverageRatio(meta, costmap, last_selected_plan_);
            if (lethal_ratio > 0.05)
            {
                should_replan = true;
            }
            double dyn_risk = ComputePathDynRisk(meta, dyn_grid, last_selected_plan_);
            if (last_plan_dyn_risk_ > 1e-3 && dyn_risk > 1.5 * last_plan_dyn_risk_)
            {
                should_replan = true;
            }
        }

        if ((now - last_plan_stamp_).toSec() >= min_replan_interval_)
        {
            should_replan = true;
        }

        if (!should_replan && !last_selected_plan_.poses.empty())
        {
            selected_goal_pub_.publish(last_selected_goal_);
            global_plan_pub_.publish(last_selected_plan_);
            std_msgs::Int32 selected_cluster_id;
            selected_cluster_id.data = current_target_id_;
            selected_cluster_id_pub_.publish(selected_cluster_id);
            ++stats_.reuse_plan;
            LogStatsIfDue(now);
            return;
        }

        std::vector<Cluster> all_valid_clusters = valid_clusters;

        std::sort(valid_clusters.begin(), valid_clusters.end(), [](const Cluster& a, const Cluster& b) {
            return a.cheap_score > b.cheap_score;
        });

        if (static_cast<int>(valid_clusters.size()) > top_k_)
        {
            valid_clusters.resize(top_k_);
        }

        struct PlanStats
        {
            int plan_attempts = 0;
            int plan_fail = 0;
            int constraint_fail = 0;
            int lock_skipped = 0;
            int angle_rejected = 0;
            int stability_rejected = 0;
        };

        Cluster* best_cluster = nullptr;
        Cluster* current_cluster = nullptr;
        bool lock_active = current_target_id_ >= 0 && now < lock_until_ && current_in_clusters;
        std::vector<Cluster*> planned_clusters;
        planned_clusters.reserve(valid_clusters.size());
        PlanStats plan_stats;

        auto PlanClusters = [&](std::vector<Cluster>& candidates, bool lock_flag,
                                Cluster*& out_best, Cluster*& out_current,
                                std::vector<Cluster*>& out_planned, PlanStats& out_stats) {
            out_best = nullptr;
            out_current = nullptr;
            out_planned.clear();
            out_stats = PlanStats{};

            std::cout << "[Planning] Starting with " << candidates.size()
                      << " clusters, lock_active=" << lock_flag << std::endl;

            for (auto& cluster : candidates)
            {
                if (lock_flag && cluster.id != current_target_id_)
                {
                    ++out_stats.lock_skipped;
                    continue;
                }
                cluster.refined_ig = ComputeRefinedIG(meta, static_grid, costmap, cluster.stance);

                std::vector<geometry_msgs::Point> path_world;
                ++out_stats.plan_attempts;
                bool planned = false;
                bool skip_constraints = false;
                if (planner_type_ == "move_base")
                {
                    geometry_msgs::Point start = robot_pose.pose.position;
                    geometry_msgs::Point goal = cluster.stance;
                    path_world.clear();
                    path_world.push_back(start);
                    path_world.push_back(goal);
                    planned = true;
                    skip_constraints = true;
                }
                else if (planner_type_ == "rrtstar")
                {
                    planned = RrtStarPlan(costmap, meta, robot_pose.pose.position, cluster.stance, path_world);
                }
                else
                {
                    planned = ThetaStarPlan(costmap, meta, robot_pose.pose.position, cluster.stance, path_world);
                }

                if (!planned)
                {
                    ++out_stats.plan_fail;
                    MarkClusterFailed(cluster.id, now);
                    continue;
                }

                double path_length = 0.0;
                double dyn_risk = 0.0;
                double unk_ratio = 0.0;
                double max_unk_run = 0.0;
                double unk_total = 0.0;
                if (!skip_constraints)
                {
                    if (!CheckPathConstraints(meta, static_grid, dyn_grid, path_world, path_length, dyn_risk, unk_ratio, max_unk_run, unk_total))
                    {
                        ++out_stats.constraint_fail;
                        MarkClusterFailed(cluster.id, now);
                        continue;
                    }
                }
                else
                {
                    path_length = std::hypot(robot_pose.pose.position.x - cluster.stance.x,
                                             robot_pose.pose.position.y - cluster.stance.y);
                }

                double unk_penalty = unk_ratio * path_length;
                const double target_heading = std::atan2(cluster.stance.y - robot_pose.pose.position.y,
                                                          cluster.stance.x - robot_pose.pose.position.x);
                const double heading_error = std::abs(NormalizeAngle(target_heading - robot_yaw));

                // 强化角度惩罚：基础惩罚 + 超限额外惩罚
                double heading_penalty = lambda_heading_ * heading_error;
                if (heading_error > max_yaw_change_)
                {
                    // 超过最大角度变化时施加二次惩罚，显著降低该目标的优先级
                    double excess_angle = heading_error - max_yaw_change_;
                    heading_penalty += yaw_change_penalty_factor_ * excess_angle * excess_angle;
                    ++out_stats.angle_rejected;
                    std::cout << "[Planning] Cluster " << cluster.id << " has large angle: "
                              << (heading_error * 180.0 / M_PI) << " deg (penalty=" << heading_penalty << ")" << std::endl;
                }

                double free_ratio = 0.0;
                double lethal_ratio = 0.0;
                double unknown_ratio = 0.0;
                bool edge_ok = false;
                if (!EvaluateGoalSafety(meta, costmap, static_grid, cluster.stance,
                                        free_ratio, lethal_ratio, unknown_ratio, edge_ok))
                {
                    ++out_stats.stability_rejected;
                    MarkClusterFailed(cluster.id, now);
                    continue;
                }

                double curvature = ComputePathCurvature(path_world);
                double stability_penalty = stability_weight_ * (
                    stability_turn_weight_ * curvature +
                    stability_yaw_weight_ * heading_error +
                    stability_dist_weight_ * path_length);
                stability_penalty += stability_free_weight_ * std::max(0.0, goal_free_ratio_min_ - free_ratio);
                stability_penalty += stability_lethal_weight_ * lethal_ratio;
                stability_penalty += stability_unknown_weight_ * unknown_ratio;

                cluster.path_cost = path_length + lambda_dyn_ * dyn_risk + lambda_unk_ * unk_penalty + heading_penalty + stability_penalty;

                ResetClusterFail(cluster.id);

                // 计算自由空间质量
                cluster.free_space_quality = ComputeFreeSpaceQuality(meta, costmap, cluster.stance);

                // 效用函数 = 信息增益 - 路径代价 + 自由空间奖励
                cluster.utility = cluster.refined_ig - cluster.path_cost + lambda_free_space_ * cluster.free_space_quality;

                out_planned.push_back(&cluster);

                cluster.path.header.frame_id = map_frame_;
                cluster.path.header.stamp = now;
                for (const auto& p : path_world)
                {
                    geometry_msgs::PoseStamped pose;
                    pose.header = cluster.path.header;
                    pose.pose.position = p;
                    pose.pose.orientation.w = 1.0;
                    cluster.path.poses.push_back(pose);
                }

                if (!out_best || cluster.utility > out_best->utility)
                {
                    out_best = &cluster;
                }
                if (cluster.id == current_target_id_)
                {
                    out_current = &cluster;
                }
            }

            return !out_planned.empty();
        };

        PlanClusters(valid_clusters, lock_active, best_cluster, current_cluster, planned_clusters, plan_stats);

        // 兜底策略：如果锁定目标不可规划或 top_k 太小，尝试全量且取消锁定
        if (planned_clusters.empty() && (lock_active || all_valid_clusters.size() > valid_clusters.size()))
        {
            std::cout << "[Planning] No feasible plan in limited/locked set. Retrying with full set and lock disabled." << std::endl;
            lock_active = false;
            valid_clusters = all_valid_clusters;
            PlanClusters(valid_clusters, lock_active, best_cluster, current_cluster, planned_clusters, plan_stats);
        }

        stats_.plan_attempts += plan_stats.plan_attempts;
        stats_.plan_fail += plan_stats.plan_fail;
        stats_.constraint_fail += plan_stats.constraint_fail;
        stats_.lock_active_skipped += plan_stats.lock_skipped;

        // ========================================
        // 区域优先探索：更新 frontier 快照并计算变化率
        // ========================================
        UpdateFrontierSnapshot(valid_clusters);
        double frontier_change_ratio = EvaluateFrontierChangeRatio(valid_clusters);

        bool selected_from_queue = false;
        if (!planned_clusters.empty() && queue_size_ > 0)
        {
            bool refresh_queue = false;

            // 条件1：队列为空
            if (global_viewpoint_queue_.empty())
            {
                refresh_queue = true;
            }

            // 条件2：超过刷新时间间隔
            if (!last_queue_build_stamp_.isZero() &&
                (now - last_queue_build_stamp_).toSec() >= queue_refresh_interval_)
            {
                refresh_queue = true;
            }

            // 条件3：frontier 变化超过阈值 AND 队列剩余不足
            const int cluster_count = static_cast<int>(valid_clusters.size());
            double remaining_ratio = static_cast<double>(global_viewpoint_queue_.size()) /
                                     static_cast<double>(std::max(1, queue_size_));
            if (frontier_change_ratio >= queue_refresh_frontier_ratio_ &&
                remaining_ratio < min_remaining_tour_ratio_)
            {
                refresh_queue = true;
            }

            // 条件4：当前目标不在有效 cluster 中
            if (current_target_id_ >= 0 && !current_in_clusters)
            {
                refresh_queue = true;
            }

            // 条件5：区域优先模式下，当前区域已完成
            if (enable_region_priority_ && IsRegionComplete(current_region_, valid_clusters))
            {
                refresh_queue = true;
                ++stats_.region_switches;
            }

            if (refresh_queue)
            {
                ++stats_.queue_refreshes;

                if (enable_region_priority_)
                {
                    // ========================================
                    // 区域优先模式：创建新区域并 TSP 排序
                    // ========================================
                    // 选择效用最高的 cluster 作为区域锚点
                    std::vector<Cluster*> sorted = planned_clusters;
                    std::sort(sorted.begin(), sorted.end(), [](const Cluster* a, const Cluster* b) {
                        return a->utility > b->utility;
                    });

                    if (!sorted.empty())
                    {
                        // 创建以最高效用 cluster 为中心的区域
                        current_region_ = CreateRegion(*sorted[0], valid_clusters);

                        // 获取区域内的 cluster
                        auto region_clusters = GetRegionClusters(current_region_, valid_clusters);

                        // 过滤出已规划的 cluster
                        std::vector<Cluster*> region_planned;
                        for (Cluster* rc : region_clusters)
                        {
                            for (Cluster* pc : planned_clusters)
                            {
                                if (rc->id == pc->id)
                                {
                                    region_planned.push_back(pc);
                                    break;
                                }
                            }
                        }

                        // TSP 排序
                        if (enable_tsp_ordering_ && !region_planned.empty())
                        {
                            current_region_.visit_sequence = ComputeGreedyTSPOrder(
                                robot_pose.pose.position, region_planned);
                            global_viewpoint_queue_ = current_region_.visit_sequence;
                        }
                        else
                        {
                            // 按效用排序
                            std::sort(region_planned.begin(), region_planned.end(),
                                      [](const Cluster* a, const Cluster* b) {
                                          return a->utility > b->utility;
                                      });
                            global_viewpoint_queue_.clear();
                            for (Cluster* c : region_planned)
                            {
                                global_viewpoint_queue_.push_back(c->id);
                            }
                        }

                        // 如果区域内 cluster 不足，补充区域外的
                        if (static_cast<int>(global_viewpoint_queue_.size()) < queue_size_)
                        {
                            std::unordered_set<int> in_queue(
                                global_viewpoint_queue_.begin(), global_viewpoint_queue_.end());
                            for (Cluster* c : sorted)
                            {
                                if (in_queue.find(c->id) == in_queue.end())
                                {
                                    global_viewpoint_queue_.push_back(c->id);
                                    if (static_cast<int>(global_viewpoint_queue_.size()) >= queue_size_)
                                    {
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
                else
                {
                    // ========================================
                    // 原有模式：按效用排序
                    // ========================================
                    std::vector<Cluster*> sorted = planned_clusters;
                    std::sort(sorted.begin(), sorted.end(), [](const Cluster* a, const Cluster* b) {
                        return a->utility > b->utility;
                    });

                    global_viewpoint_queue_.clear();
                    const int limit = std::min(queue_size_, static_cast<int>(sorted.size()));
                    for (int i = 0; i < limit; ++i)
                    {
                        global_viewpoint_queue_.push_back(sorted[i]->id);
                    }
                }

                // 保持当前目标在队列前端（如果仍有效）
                if (current_target_id_ >= 0 && current_in_clusters)
                {
                    auto it = std::find(global_viewpoint_queue_.begin(), global_viewpoint_queue_.end(), current_target_id_);
                    if (it != global_viewpoint_queue_.end())
                    {
                        global_viewpoint_queue_.erase(it);
                        global_viewpoint_queue_.push_front(current_target_id_);
                    }
                }

                last_queue_build_stamp_ = now;
                last_queue_cluster_count_ = cluster_count;
            }

            // 从队列中选择目标
            if (lock_active && current_cluster)
            {
                best_cluster = current_cluster;
                selected_from_queue = true;
            }
            else
            {
                while (!global_viewpoint_queue_.empty())
                {
                    const int candidate_id = global_viewpoint_queue_.front();
                    auto it = std::find_if(planned_clusters.begin(), planned_clusters.end(),
                                           [candidate_id](const Cluster* c) { return c->id == candidate_id; });
                    if (it == planned_clusters.end())
                    {
                        global_viewpoint_queue_.pop_front();
                        continue;
                    }
                    best_cluster = *it;
                    selected_from_queue = true;
                    break;
                }
            }
        }

        if (!best_cluster)
        {
            ++stats_.best_missing;
            std::cout << "\n" << std::string(60, '=') << "\n";
            std::cout << "[Frontier] ⚠️  NO GOALS AVAILABLE! \n";
            std::cout << std::string(60, '=') << "\n";
            std::cout << "Diagnosis:\n";
            std::cout << "  frontiers detected: " << frontiers.size() << "\n";
            std::cout << "  clusters formed: " << clusters.size() << "\n";
            std::cout << "  valid_clusters (with stance): " << valid_clusters.size() << "\n";
            std::cout << "  planned_clusters: " << planned_clusters.size() << "\n";
            std::cout << "  plan_attempts: " << plan_stats.plan_attempts << "\n";
            std::cout << "  plan_fail: " << plan_stats.plan_fail << "\n";
            std::cout << "  constraint_fail: " << plan_stats.constraint_fail << "\n";
            std::cout << "  lock_skipped: " << plan_stats.lock_skipped << "\n";
            std::cout << "  stability_rejected: " << plan_stats.stability_rejected << "\n";
            std::cout << "  angle_rejected (>" << (max_yaw_change_ * 180.0 / M_PI) << " deg): " << plan_stats.angle_rejected << "\n";
            std::cout << "\nPossible solutions:\n";
            if (plan_stats.angle_rejected > 0 && planned_clusters.empty())
            {
                std::cout << "  🔧 Some/all goals have large angle penalties!\n";
                std::cout << "     Try: rosparam set /ydm_frontier_explorer/max_yaw_change 1.57  # 90 deg\n";
                std::cout << "     Or:  rosparam set /ydm_frontier_explorer/lambda_heading 20.0\n";
            }
            if (plan_stats.plan_fail > 0)
            {
                std::cout << "  🔧 Planning failures detected\n";
                std::cout << "     Check: costmap inflation, lethal_th (current: " << lethal_th_ << ")\n";
            }
            if (plan_stats.constraint_fail > 0)
            {
                std::cout << "  🔧 Path constraint violations\n";
                std::cout << "     Check: unknown_ratio_max (current: " << unknown_ratio_max_ << ")\n";
            }
            if (plan_stats.stability_rejected > 0)
            {
                std::cout << "  🔧 Goals rejected for SLAM stability\n";
                std::cout << "     Check: goal_free_ratio_min (current: " << goal_free_ratio_min_ << ")\n";
                std::cout << "     Check: goal_lethal_ratio_max (current: " << goal_lethal_ratio_max_ << ")\n";
                std::cout << "     Check: goal_unknown_ratio_max (current: " << goal_unknown_ratio_max_ << ")\n";
                std::cout << "     Check: goal_edge_margin (current: " << goal_edge_margin_ << ")\n";
            }
            std::cout << std::string(60, '=') << "\n\n";
            LogStatsIfDue(now);
            return;
        }

        if (!selected_from_queue && !lock_active && current_cluster && best_cluster->id != current_target_id_)
        {
            const double cur_u = current_cluster->utility;
            const double best_u = best_cluster->utility;
            const double improve = best_u - cur_u;
            const double ratio_req = (std::abs(cur_u) < 1e-3) ? utility_switch_margin_ : utility_switch_ratio_ * std::abs(cur_u);
            const double required = std::max(utility_switch_margin_, ratio_req);

            double time_since_switch = (now - last_goal_switch_stamp_).toSec();
            if (!last_goal_switch_stamp_.isZero() && time_since_switch < goal_switch_min_time_)
            {
                double dist_change = std::hypot(current_cluster->stance.x - best_cluster->stance.x,
                                                current_cluster->stance.y - best_cluster->stance.y);
                if (dist_change < goal_switch_min_dist_)
                {
                    best_cluster = current_cluster;
                    ++stats_.hysteresis_hold;
                }
            }

            if (best_cluster->id != current_target_id_ && improve < required)
            {
                best_cluster = current_cluster;
                ++stats_.hysteresis_hold;
            }
        }

        if (current_target_id_ != best_cluster->id)
        {
            current_target_id_ = best_cluster->id;
            lock_until_ = now + ros::Duration(lock_duration_);
            last_goal_switch_stamp_ = now;
        }

        double dist_to_goal = std::hypot(robot_pose.pose.position.x - best_cluster->stance.x,
                                         robot_pose.pose.position.y - best_cluster->stance.y);
        if (dist_to_goal < goal_reached_dist_)
        {
            ++stats_.goal_reached;
            LogStatsIfDue(now);
            SetClusterCooldown(best_cluster->id, now);

            // 记录已访问的 cluster
            visited_cluster_ids_.insert(best_cluster->id);

            // 应用相关性衰减（如果启用）
            ApplyCorrelationDecay(valid_clusters, best_cluster->id);

            // 更新区域已访问计数
            if (enable_region_priority_ && current_region_.is_active)
            {
                ++current_region_.visited_clusters;
            }

            if (!global_viewpoint_queue_.empty())
            {
                auto it = std::remove(global_viewpoint_queue_.begin(), global_viewpoint_queue_.end(), best_cluster->id);
                if (it != global_viewpoint_queue_.end())
                {
                    global_viewpoint_queue_.erase(it, global_viewpoint_queue_.end());
                }
            }
            current_target_id_ = -1;
            last_selected_plan_.poses.clear();
            return;
        }

        geometry_msgs::PoseStamped selected_goal;
        selected_goal.header.stamp = now;
        selected_goal.header.frame_id = map_frame_;
        selected_goal.pose.position = best_cluster->stance;
        // Keep current heading to avoid large in-place rotations caused by forcing yaw=0.
        // Local planners can still rotate as needed while tracking the path.
        selected_goal.pose.orientation = robot_pose.pose.orientation;

        std_msgs::Int32 selected_cluster_id;
        selected_cluster_id.data = best_cluster->id;

        selected_goal_pub_.publish(selected_goal);
        global_plan_pub_.publish(best_cluster->path);
        selected_cluster_id_pub_.publish(selected_cluster_id);

        if (publish_move_base_goal_)
        {
            const bool goal_changed = (last_move_base_goal_cluster_id_ != best_cluster->id);

            // Stability check: Prevent rapid goal switching which kills SLAM
            double time_since_last = (now - last_move_base_goal_stamp_).toSec();
            double dist_change = std::hypot(selected_goal.pose.position.x - last_move_base_goal_.pose.position.x,
                                            selected_goal.pose.position.y - last_move_base_goal_.pose.position.y);
            
            // 计算切换到新目标需要的角度变化
            const double switch_heading = std::atan2(selected_goal.pose.position.y - robot_pose.pose.position.y,
                                                      selected_goal.pose.position.x - robot_pose.pose.position.x);
            const double switch_angle_change = std::abs(NormalizeAngle(switch_heading - robot_yaw));
            
            // Allow switch if: >5s passed OR target moved significantly (>2m) AND angle change is reasonable
            // 防止切换到需要大幅度旋转的目标，保护SLAM跟踪
            bool allow_switch = ((time_since_last > 5.0) || (dist_change > 2.0)) && 
                                (switch_angle_change < max_yaw_change_ * 1.5);

            // Force republish if enough time passed, even if goal hasn't changed (Keep-alive)
            bool keep_alive = (!goal_changed && time_since_last > 2.0);

            if ((goal_changed && allow_switch) || keep_alive)
            {
                move_base_goal_pub_.publish(selected_goal);
                last_move_base_goal_ = selected_goal;
                last_move_base_goal_stamp_ = now;
                last_move_base_goal_cluster_id_ = best_cluster->id;
                if (goal_changed) {
                    ROS_INFO("[FrontierExplorer] Switching goal to Cluster %d (Dist: %.2f, Time: %.1fs)", 
                             best_cluster->id, dist_change, time_since_last);
                }
            }
        }

        last_selected_goal_ = selected_goal;
        last_selected_plan_ = best_cluster->path;
        last_plan_stamp_ = now;
        last_plan_dyn_risk_ = ComputePathDynRisk(meta, dyn_grid, best_cluster->path);
        ++stats_.publish_new;
        LogStatsIfDue(now);
    }

    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;

    ros::Subscriber global_costmap_sub_;
    ros::Subscriber global_static_sub_;
    ros::Subscriber global_dyn_sub_;
    ros::Subscriber teb_fail_sub_;

    ros::Publisher frontier_points_pub_;
    ros::Publisher frontier_clusters_pub_;
    ros::Publisher selected_goal_pub_;
    ros::Publisher global_plan_pub_;
    ros::Publisher selected_cluster_id_pub_;
    ros::Publisher cluster_scores_pub_;
    ros::Publisher move_base_goal_pub_;

    ros::Timer publish_timer_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::mutex data_mutex_;

    nav_msgs::OccupancyGrid global_costmap_;
    nav_msgs::OccupancyGrid global_static_;
    nav_msgs::OccupancyGrid global_dyn_;

    ros::Time last_costmap_stamp_;
    ros::Time last_static_stamp_;
    ros::Time last_dyn_stamp_;
    ros::Time last_plan_stamp_;

    std::string global_costmap_topic_;
    std::string global_static_topic_;
    std::string global_dyn_topic_;
    std::string map_frame_;
    std::string base_frame_;
    std::string teb_fail_topic_;
    std::string planner_type_;
    std::string move_base_goal_topic_;
    double publish_rate_hz_ = 0.5;

    int free_th_ = 25;
    int lethal_th_ = 100;
    int min_cluster_cells_ = 15;
    double r_min_ = 0.6;
    double r_max_ = 1.0;
    double r_step_ = 0.1;
    double stance_angle_step_deg_ = 15.0;
    double dyn_block_th_ = 0.65;
    double goal_dyn_check_radius_ = 0.5;
    double r_gain_ = 3.0;
    int top_k_ = 4;
    double r_ig_ = 4.5;
    double ig_angle_step_deg_ = 5.0;
    double lambda_dyn_ = 50.0;
    double lambda_unk_ = 2.0;
    double lambda_free_space_ = 5.0;           // 自由空间权重
    double lambda_heading_ = 30.0;             // 朝向一致性惩罚
    double max_yaw_change_ = 1.047;            // 最大允许角度变化 (rad), ~60度
    double yaw_change_penalty_factor_ = 150.0; // 超限角度变化的额外惩罚系数
    bool enable_path_smoothing_ = true;        // 启用路径平滑
    int path_smooth_iterations_ = 5;           // 路径平滑迭代次数
    double free_space_check_radius_ = 3.0;     // 自由空间检查半径 (m)
    double min_free_space_clearance_ = 0.6;    // 最小间隙要求 (m)
    double stability_weight_ = 1.0;            // 稳定性总体权重
    double stability_turn_weight_ = 0.6;       // 曲率惩罚
    double stability_yaw_weight_ = 0.8;        // 航向变化惩罚
    double stability_dist_weight_ = 0.2;       // 路径长度惩罚
    double stability_free_weight_ = 2.0;       // 目标周围自由度奖励/惩罚
    double stability_lethal_weight_ = 2.5;     // 目标周围致命栅格惩罚
    double stability_unknown_weight_ = 1.0;    // 目标周围未知栅格惩罚
    double goal_safety_radius_ = 0.6;          // 目标安全检查半径
    double goal_free_ratio_min_ = 0.6;         // 目标周围最小自由比例
    double goal_lethal_ratio_max_ = 0.2;       // 目标周围最大致命比例
    double goal_unknown_ratio_max_ = 0.35;     // 目标周围最大未知比例
    double goal_edge_margin_ = 0.5;            // 目标距离地图边缘最小距离
    double unknown_ratio_max_ = 0.20;
    double max_unk_run_ = 1.0;
    double unknown_total_max_ = 3.0;
    double cluster_match_dist_ = 2.5;
    double lock_duration_ = 10.0;
    double cooldown_duration_ = 30.0;
    double fail_cooldown_duration_ = 60.0;
    double goal_reached_dist_ = 0.6;
    double min_replan_interval_ = 4.0;
    double utility_switch_ratio_ = 1.15;
    double utility_switch_margin_ = 0.5;
    double goal_switch_min_time_ = 5.0;
    double goal_switch_min_dist_ = 2.0;

    int queue_size_ = 6;
    double queue_refresh_interval_ = 12.0;
    double queue_refresh_frontier_ratio_ = 0.30;

    // 区域优先探索参数
    bool enable_region_priority_ = true;
    double region_radius_ = 5.0;
    double region_completion_threshold_ = 0.8;
    double region_switch_penalty_ = 2.0;
    double min_remaining_tour_ratio_ = 0.3;

    // TSP 排序
    bool enable_tsp_ordering_ = true;
    int tsp_max_clusters_ = 8;

    // 相关性衰减
    bool enable_correlation_decay_ = false;
    double correlation_decay_radius_ = 3.0;
    double correlation_decay_factor_ = 0.3;

    // 区域状态
    ExplorationRegion current_region_;
    int next_region_id_ = 1;

    // Frontier 变化追踪
    FrontierSnapshot last_snapshot_;
    FrontierSnapshot current_snapshot_;

    // 已访问 cluster 追踪
    std::unordered_set<int> visited_cluster_ids_;

    int fail_count_threshold_ = 10;
    int teb_fail_count_ = 0;
    int cluster_fail_limit_ = 3;

    bool publish_move_base_goal_ = true;

    geometry_msgs::PoseStamped last_selected_goal_;
    nav_msgs::Path last_selected_plan_;
    double last_plan_dyn_risk_ = 0.0;

    geometry_msgs::PoseStamped last_move_base_goal_;
    ros::Time last_move_base_goal_stamp_;
    int last_move_base_goal_cluster_id_ = -1;

    DebugStats stats_;
    ros::Time last_stats_print_;

    int next_cluster_id_ = 1;
    int current_target_id_ = -1;
    ros::Time lock_until_;
    ros::Time last_goal_switch_stamp_;
    std::unordered_map<int, ros::Time> cluster_cooldown_until_;
    std::unordered_map<int, std::pair<double, double>> prev_clusters_;
    std::unordered_map<int, int> cluster_fail_counts_;

    std::deque<int> global_viewpoint_queue_;
    ros::Time last_queue_build_stamp_;
    int last_queue_cluster_count_ = -1;

    int rrt_max_iters_ = 1200;
    double rrt_step_ = 0.6;
    double rrt_goal_radius_ = 0.7;
    double rrt_goal_bias_ = 0.15;
    double rrt_rewire_radius_ = 1.5;

    std::mt19937 rng_{std::random_device{}()};
};
} // namespace ydm_exploration_planner

int main(int argc, char** argv)
{
    ros::init(argc, argv, "ydm_frontier_explorer");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    ydm_exploration_planner::FrontierExplorer node(nh, pnh);
    ros::spin();
    return 0;
}
