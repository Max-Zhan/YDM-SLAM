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
#include <limits>
#include <mutex>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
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
    };

    void LoadParams()
    {
        pnh_.param<std::string>("global_costmap_topic", global_costmap_topic_, std::string("/ydm/global_costmap_inflated"));
        pnh_.param<std::string>("global_static_topic", global_static_topic_, std::string("/ydm/global_static"));
        pnh_.param<std::string>("global_dyn_topic", global_dyn_topic_, std::string("/ydm/global_dyn"));
        pnh_.param<std::string>("map_frame", map_frame_, std::string("map"));
        pnh_.param<std::string>("base_frame", base_frame_, std::string("base_link"));
        pnh_.param<double>("publish_rate_hz", publish_rate_hz_, 1.0);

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
        pnh_.param<int>("top_k", top_k_, 6);
        pnh_.param<double>("r_ig", r_ig_, 4.5);
        pnh_.param<double>("ig_angle_step_deg", ig_angle_step_deg_, 5.0);
        pnh_.param<double>("lambda_dyn", lambda_dyn_, 50.0);
        pnh_.param<double>("lambda_unk", lambda_unk_, 2.0);
        pnh_.param<double>("unknown_ratio_max", unknown_ratio_max_, 0.20);
        pnh_.param<double>("max_unk_run", max_unk_run_, 1.0);
        pnh_.param<double>("unknown_total_max", unknown_total_max_, 3.0);
        pnh_.param<double>("cluster_match_dist", cluster_match_dist_, 1.0);
        pnh_.param<double>("lock_duration", lock_duration_, 6.0);
        pnh_.param<double>("cooldown_duration", cooldown_duration_, 20.0);
        pnh_.param<double>("goal_reached_dist", goal_reached_dist_, 0.6);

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
            publish_rate_hz_ = 1.0;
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
    }

    bool ComputeStance(const Cluster& cluster,
                       const GridMeta& meta,
                       const nav_msgs::OccupancyGrid& costmap,
                       const nav_msgs::OccupancyGrid& static_grid,
                       const nav_msgs::OccupancyGrid& dyn_grid,
                       double robot_yaw,
                       geometry_msgs::Point& stance) const
    {
        std::vector<double> angle_offsets;
        const double step = stance_angle_step_deg_ * M_PI / 180.0;
        angle_offsets.push_back(0.0);
        for (int i = 1; i < 24; ++i)
        {
            angle_offsets.push_back(i * step);
            angle_offsets.push_back(-i * step);
            if (i * step > M_PI)
            {
                break;
            }
        }

        for (double r = r_min_; r <= r_max_ + 1e-3; r += r_step_)
        {
            for (double off : angle_offsets)
            {
                double ang = NormalizeAngle(robot_yaw + off);
                double wx = cluster.centroid_x + r * std::cos(ang);
                double wy = cluster.centroid_y + r * std::sin(ang);

                int gx = 0;
                int gy = 0;
                if (!WorldToGrid(meta, wx, wy, gx, gy))
                {
                    continue;
                }
                if (IsUnknown(static_grid, meta, gx, gy))
                {
                    continue;
                }
                if (IsLethal(costmap, meta, gx, gy))
                {
                    continue;
                }
                if (!CheckDynamicAround(dyn_grid, meta, gx, gy, goal_dyn_check_radius_))
                {
                    continue;
                }
                stance = GridToWorld(meta, gx, gy);
                return true;
            }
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
           << " goal_reached=" << stats_.goal_reached;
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
        return true;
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
            }
            else
            {
                ++stats_.no_valid_stance;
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
            LogStatsIfDue(now);
            return;
        }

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

        if ((now - last_plan_stamp_).toSec() >= 1.0)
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

        std::sort(valid_clusters.begin(), valid_clusters.end(), [](const Cluster& a, const Cluster& b) {
            return a.cheap_score > b.cheap_score;
        });

        if (static_cast<int>(valid_clusters.size()) > top_k_)
        {
            valid_clusters.resize(top_k_);
        }

        Cluster* best_cluster = nullptr;
        bool lock_active = current_target_id_ >= 0 && now < lock_until_ && current_in_clusters;
        int plan_attempts = 0;
        int plan_fail = 0;
        int constraint_fail = 0;
        int lock_skipped = 0;
        for (auto& cluster : valid_clusters)
        {
            if (lock_active && cluster.id != current_target_id_)
            {
                ++lock_skipped;
                continue;
            }
            cluster.refined_ig = ComputeRefinedIG(meta, static_grid, costmap, cluster.stance);

            std::vector<geometry_msgs::Point> path_world;
            ++plan_attempts;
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
                ++plan_fail;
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
                    ++constraint_fail;
                    continue;
                }
            }
            else
            {
                path_length = std::hypot(robot_pose.pose.position.x - cluster.stance.x,
                                         robot_pose.pose.position.y - cluster.stance.y);
            }

            double unk_penalty = unk_ratio * path_length;
            cluster.path_cost = path_length + lambda_dyn_ * dyn_risk + lambda_unk_ * unk_penalty;
            cluster.utility = cluster.refined_ig - cluster.path_cost;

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

            if (!best_cluster || cluster.utility > best_cluster->utility)
            {
                best_cluster = &cluster;
            }
        }
        stats_.plan_attempts += plan_attempts;
        stats_.plan_fail += plan_fail;
        stats_.constraint_fail += constraint_fail;
        stats_.lock_active_skipped += lock_skipped;

        if (!best_cluster)
        {
            ++stats_.best_missing;
            LogStatsIfDue(now);
            return;
        }

        if (current_target_id_ != best_cluster->id)
        {
            current_target_id_ = best_cluster->id;
            lock_until_ = now + ros::Duration(lock_duration_);
        }

        double dist_to_goal = std::hypot(robot_pose.pose.position.x - best_cluster->stance.x,
                                         robot_pose.pose.position.y - best_cluster->stance.y);
        if (dist_to_goal < goal_reached_dist_)
        {
            ++stats_.goal_reached;
            LogStatsIfDue(now);
            SetClusterCooldown(best_cluster->id, now);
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
            
            // Allow switch if: >5s passed OR target moved significantly (>2m)
            bool allow_switch = (time_since_last > 5.0) || (dist_change > 2.0);

            if (goal_changed && allow_switch)
            {
                move_base_goal_pub_.publish(selected_goal);
                last_move_base_goal_ = selected_goal;
                last_move_base_goal_stamp_ = now;
                last_move_base_goal_cluster_id_ = best_cluster->id;
                ROS_INFO("[FrontierExplorer] Switching goal to Cluster %d (Dist: %.2f, Time: %.1fs)", 
                         best_cluster->id, dist_change, time_since_last);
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
    double publish_rate_hz_ = 1.0;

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
    int top_k_ = 6;
    double r_ig_ = 4.5;
    double ig_angle_step_deg_ = 5.0;
    double lambda_dyn_ = 50.0;
    double lambda_unk_ = 2.0;
    double unknown_ratio_max_ = 0.20;
    double max_unk_run_ = 1.0;
    double unknown_total_max_ = 3.0;
    double cluster_match_dist_ = 1.0;
    double lock_duration_ = 6.0;
    double cooldown_duration_ = 20.0;
    double goal_reached_dist_ = 0.6;

    int fail_count_threshold_ = 10;
    int teb_fail_count_ = 0;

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
    std::unordered_map<int, ros::Time> cluster_cooldown_until_;
    std::unordered_map<int, std::pair<double, double>> prev_clusters_;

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
