#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <nav_core/base_global_planner.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <pluginlib/class_list_macros.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace ydm_exploration_planner
{
class YdmThetaStarPlanner : public nav_core::BaseGlobalPlanner
{
public:
    YdmThetaStarPlanner() = default;
    YdmThetaStarPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
    {
        initialize(std::move(name), costmap_ros);
    }

    void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override
    {
        if (initialized_)
        {
            return;
        }
        costmap_ros_ = costmap_ros;
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~" + name);

        pnh.param<std::string>("global_costmap_topic", global_costmap_topic_, std::string("/ydm/global_costmap_inflated"));
        pnh.param<std::string>("global_static_topic", global_static_topic_, std::string("/ydm/global_static"));
        pnh.param<std::string>("global_dyn_topic", global_dyn_topic_, std::string("/ydm/global_dyn"));

        pnh.param<int>("free_th", free_th_, 25);
        pnh.param<int>("lethal_th", lethal_th_, 50);  // Lowered from 100 for exponential decay costmap
        pnh.param<double>("lambda_dyn", lambda_dyn_, 50.0);
        pnh.param<double>("unknown_ratio_max", unknown_ratio_max_, 0.20);
        pnh.param<double>("max_unk_run", max_unk_run_, 1.0);
        pnh.param<double>("unknown_total_max", unknown_total_max_, 3.0);

        sub_costmap_ = nh.subscribe(global_costmap_topic_, 1, &YdmThetaStarPlanner::OnCostmap, this);
        sub_static_ = nh.subscribe(global_static_topic_, 1, &YdmThetaStarPlanner::OnStatic, this);
        sub_dyn_ = nh.subscribe(global_dyn_topic_, 1, &YdmThetaStarPlanner::OnDyn, this);

        path_pub_ = nh.advertise<nav_msgs::Path>("/ydm/global_plan", 1, true);

        initialized_ = true;
        ROS_INFO("[YdmThetaStarPlanner] initialized");
    }

    bool makePlan(const geometry_msgs::PoseStamped& start,
                  const geometry_msgs::PoseStamped& goal,
                  std::vector<geometry_msgs::PoseStamped>& plan) override
    {
        plan.clear();
        if (!HasValidData(costmap_) || !HasValidData(static_grid_))
        {
            ROS_WARN_THROTTLE(2.0, "[YdmThetaStarPlanner] missing costmap/static grid");
            return false;
        }

        GridMeta meta = GetGridMeta(costmap_);
        std::vector<geometry_msgs::Point> path_world;
        if (!ThetaStarPlan(costmap_, meta, start.pose.position, goal.pose.position, path_world))
        {
            return false;
        }

        double path_length = 0.0;
        double dyn_risk = 0.0;
        double unk_ratio = 0.0;
        double max_unk_run = 0.0;
        double unk_total = 0.0;
        if (!CheckPathConstraints(meta, static_grid_, dyn_grid_, path_world, path_length, dyn_risk, unk_ratio, max_unk_run, unk_total))
        {
            return false;
        }

        nav_msgs::Path path_msg;
        path_msg.header.frame_id = start.header.frame_id;
        path_msg.header.stamp = ros::Time::now();

        for (const auto& p : path_world)
        {
            geometry_msgs::PoseStamped pose;
            pose.header = path_msg.header;
            pose.pose.position = p;
            pose.pose.orientation.w = 1.0;
            plan.push_back(pose);
            path_msg.poses.push_back(pose);
        }

        path_pub_.publish(path_msg);
        return true;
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

    struct Node
    {
        int idx = 0;
        double f = 0.0;
    };

    struct NodeCmp
    {
        bool operator()(const Node& a, const Node& b) const { return a.f > b.f; }
    };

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

    static int Index(const GridMeta& meta, int gx, int gy)
    {
        return gy * static_cast<int>(meta.width) + gx;
    }

    static bool InBounds(const GridMeta& meta, int gx, int gy)
    {
        return gx >= 0 && gy >= 0 && gx < static_cast<int>(meta.width) && gy < static_cast<int>(meta.height);
    }

    static bool WorldToGrid(const GridMeta& meta, double wx, double wy, int& gx, int& gy)
    {
        if (meta.resolution <= 0.0)
        {
            return false;
        }
        gx = static_cast<int>(std::floor((wx - meta.origin_x) / meta.resolution));
        gy = static_cast<int>(std::floor((wy - meta.origin_y) / meta.resolution));
        return InBounds(meta, gx, gy);
    }

    static geometry_msgs::Point GridToWorld(const GridMeta& meta, int gx, int gy)
    {
        geometry_msgs::Point p;
        p.x = meta.origin_x + (static_cast<double>(gx) + 0.5) * meta.resolution;
        p.y = meta.origin_y + (static_cast<double>(gy) + 0.5) * meta.resolution;
        p.z = 0.0;
        return p;
    }

    int8_t GetCell(const nav_msgs::OccupancyGrid& grid, const GridMeta& meta, int gx, int gy) const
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

        std::priority_queue<Node, std::vector<Node>, NodeCmp> open;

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

                double dyn_penalty = 0.0;
                if (HasValidData(dyn_grid_))
                {
                    dyn_penalty = lambda_dyn_ * GetDynProb(dyn_grid_, meta, nx, ny) * meta.resolution;
                }

                tentative_g += dyn_penalty;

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

    void OnCostmap(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        costmap_ = *msg;
    }

    void OnStatic(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        static_grid_ = *msg;
    }

    void OnDyn(const nav_msgs::OccupancyGrid::ConstPtr& msg)
    {
        dyn_grid_ = *msg;
    }

    bool initialized_ = false;
    costmap_2d::Costmap2DROS* costmap_ros_ = nullptr;

    ros::Subscriber sub_costmap_;
    ros::Subscriber sub_static_;
    ros::Subscriber sub_dyn_;
    ros::Publisher path_pub_;

    nav_msgs::OccupancyGrid costmap_;
    nav_msgs::OccupancyGrid static_grid_;
    nav_msgs::OccupancyGrid dyn_grid_;

    std::string global_costmap_topic_;
    std::string global_static_topic_;
    std::string global_dyn_topic_;

    int free_th_ = 25;
    int lethal_th_ = 100;
    double lambda_dyn_ = 50.0;
    double unknown_ratio_max_ = 0.20;
    double max_unk_run_ = 1.0;
    double unknown_total_max_ = 3.0;
};
} // namespace ydm_exploration_planner

PLUGINLIB_EXPORT_CLASS(ydm_exploration_planner::YdmThetaStarPlanner, nav_core::BaseGlobalPlanner)
