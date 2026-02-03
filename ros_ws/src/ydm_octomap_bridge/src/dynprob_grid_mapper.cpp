#include <ros/ros.h>

#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Empty.h>
#include <std_srvs/Empty.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cstring>
#include <cmath>
#include <cstdint>
#include <atomic>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

namespace {

struct GridParams {
  std::string frame_id;
  double resolution_m = 0.10;
  double size_m = 80.0;
  int width = 800;
  int height = 800;
  double origin_x_m = -40.0;
  double origin_y_m = -40.0;
};

inline int ClampInt(int v, int lo, int hi) { return std::max(lo, std::min(hi, v)); }

inline bool WorldToGrid(const GridParams& gp, double x_m, double y_m, int* gx, int* gy) {
  const int ix = static_cast<int>(std::floor((x_m - gp.origin_x_m) / gp.resolution_m));
  const int iy = static_cast<int>(std::floor((y_m - gp.origin_y_m) / gp.resolution_m));
  if (ix < 0 || iy < 0 || ix >= gp.width || iy >= gp.height) return false;
  *gx = ix;
  *gy = iy;
  return true;
}

inline void GridToWorldCenter(const GridParams& gp, int gx, int gy, double* x_m, double* y_m) {
  *x_m = gp.origin_x_m + (gx + 0.5) * gp.resolution_m;
  *y_m = gp.origin_y_m + (gy + 0.5) * gp.resolution_m;
}

inline int Index(const GridParams& gp, int gx, int gy) { return gy * gp.width + gx; }

// Bresenham line iterator (inclusive start, exclusive end by default usage).
template <typename F>
void Bresenham(int x0, int y0, int x1, int y1, F&& fn) {
  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;
  int x = x0;
  int y = y0;
  while (true) {
    if (!fn(x, y)) break;
    if (x == x1 && y == y1) break;
    const int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x += sx;
    }
    if (e2 < dx) {
      err += dx;
      y += sy;
    }
  }
}

inline float LogOdds(float p) { return std::log(p / (1.0f - p)); }
inline float ProbFromLogOdds(float l) { return 1.0f - 1.0f / (1.0f + std::exp(l)); }

struct DistanceNode {
  int idx = 0;
  float dist = 0.0f;
};

struct DistanceNodeCmp {
  bool operator()(const DistanceNode& a, const DistanceNode& b) const { return a.dist > b.dist; }
};

inline std::vector<float> ComputeDistanceMap(int width,
                                             int height,
                                             double resolution,
                                             const std::vector<uint8_t>& obstacle_mask) {
  const int total = width * height;
  std::vector<float> dist(total, std::numeric_limits<float>::infinity());
  std::priority_queue<DistanceNode, std::vector<DistanceNode>, DistanceNodeCmp> pq;

  for (int i = 0; i < total; ++i) {
    if (obstacle_mask[i]) {
      dist[i] = 0.0f;
      pq.push({i, 0.0f});
    }
  }

  const int dirs[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  const float diag = static_cast<float>(std::sqrt(2.0) * resolution);
  const float step = static_cast<float>(resolution);

  while (!pq.empty()) {
    DistanceNode node = pq.top();
    pq.pop();
    if (node.dist > dist[node.idx]) {
      continue;
    }
    const int x = node.idx % width;
    const int y = node.idx / width;
    for (const auto& d : dirs) {
      const int nx = x + d[0];
      const int ny = y + d[1];
      if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
        continue;
      }
      const int nidx = ny * width + nx;
      const float cost = (d[0] == 0 || d[1] == 0) ? step : diag;
      const float nd = node.dist + cost;
      if (nd < dist[nidx]) {
        dist[nidx] = nd;
        pq.push({nidx, nd});
      }
    }
  }
  return dist;
}

// Extract alpha from packed float rgb in PointCloud2 (field named "rgb" or "rgba" commonly).
inline bool ExtractAlphaFromFloat(float rgb_float, uint8_t* a) {
  static_assert(sizeof(float) == sizeof(uint32_t), "float must be 32-bit");
  uint32_t u = 0;
  std::memcpy(&u, &rgb_float, sizeof(uint32_t));
  *a = static_cast<uint8_t>((u >> 24) & 0xFF);
  return true;
}

}  // namespace

class DynProbGridMapper {
 public:
  DynProbGridMapper() : tf_listener_(tf_buffer_) {
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    pnh.param<std::string>("static_topic", static_topic_, std::string("/ydm/static_cloud_cam"));
    pnh.param<std::string>("static_map_topic", static_map_topic_, std::string("/ydm/static_cloud_map"));
    pnh.param<std::string>("dynamic_topic", dynamic_topic_, std::string("/ydm/dynamic_cloud_cam"));
    pnh.param<std::string>("free_topic", free_topic_, std::string("/ydm/free_space_cloud_cam"));

    pnh.param<std::string>("global_frame", global_gp_.frame_id, std::string("map"));
    pnh.param<double>("global_resolution", global_gp_.resolution_m, 0.10);
    pnh.param<double>("global_size", global_gp_.size_m, 80.0);

    pnh.param<std::string>("local_frame", local_frame_, std::string("odom"));
    pnh.param<std::string>("base_frame", base_frame_, std::string("base_link"));
    pnh.param<double>("local_resolution", local_resolution_m_, 0.05);
    pnh.param<double>("local_size", local_size_m_, 20.0);
    pnh.param<double>("local_clear_radius", local_clear_radius_m_, 0.35);
    pnh.param<double>("global_clear_radius", global_clear_radius_m_, 0.8);

    pnh.param<double>("update_rate_hz", update_rate_hz_, 5.0);
    // If clouds stop updating (e.g., robot static, no new keyframes), fall back to ROS time.
    pnh.param<double>("stale_stamp_sec", stale_stamp_sec_, 2.0);
    // Local map behavior for unknown cells: 0 keeps them traversable.
    pnh.param<int>("local_unknown_cost", local_unknown_cost_, 0);

    // Strict time sync + rotation gating to prevent smearing during fast turns
    pnh.param<bool>("strict_time_sync", strict_time_sync_, true);
    pnh.param<double>("max_time_skew", max_time_skew_, 0.05);
    pnh.param<double>("max_yaw_rate", max_yaw_rate_, 0.8);

    // Optional fixed sensor extrinsic rotation correction (RPY in radians)
    pnh.param<bool>("enable_extrinsic_correction", enable_extrinsic_correction_, false);
    pnh.param<double>("sensor_rpy_roll", sensor_rpy_roll_, 0.0);
    pnh.param<double>("sensor_rpy_pitch", sensor_rpy_pitch_, 0.0);
    pnh.param<double>("sensor_rpy_yaw", sensor_rpy_yaw_, 0.0);

    pnh.param<double>("static_w_min", static_w_min_, 0.30);
    pnh.param<double>("p_hit", p_hit_, 0.70);
    pnh.param<double>("p_miss", p_miss_, 0.40);
    pnh.param<double>("p_occ_th", p_occ_th_, 0.55);
    pnh.param<double>("p_free_th", p_free_th_, 0.40);

    pnh.param<double>("tau_dyn", tau_dyn_s_, 2.0);
    pnh.param<double>("dyn_block_th", dyn_block_th_, 0.65);
    pnh.param<double>("k_dyn_global", k_dyn_global_, 50.0);

    // Static occupancy decay parameters (to handle SLAM drift artifacts)
    pnh.param<double>("tau_static", tau_static_s_, 10.0);  // Time constant for static decay (seconds)
    pnh.param<double>("static_decay_rate", static_decay_rate_, 0.3);  // Log-odds decay per tau_static

    pnh.param<double>("r_inflation_static", r_inflation_static_, 0.35);
    pnh.param<double>("r_inflation_dyn_extra", r_inflation_dyn_extra_, 0.10);
    pnh.param<int>("inflation_cost_lethal", inflation_cost_lethal_, 100);
    pnh.param<double>("inflation_decay_factor", inflation_decay_factor_, 3.0);

    pnh.param<double>("max_range", max_range_m_, 8.0);

    // Height filtering: only consider obstacles between these Z values in world frame
    pnh.param<double>("obstacle_min_z", obstacle_min_z_, 0.05);  // Ignore ground (< 15cm)
    pnh.param<double>("obstacle_max_z", obstacle_max_z_, 3.0);   // Ignore ceiling (> 2m)

    InitGlobalGrid();

    sub_static_ = nh.subscribe(static_topic_, 1, &DynProbGridMapper::OnStatic, this);
    sub_static_map_ = nh.subscribe(static_map_topic_, 1, &DynProbGridMapper::OnStaticMap, this);
    sub_dynamic_ = nh.subscribe(dynamic_topic_, 1, &DynProbGridMapper::OnDynamic, this);
    sub_free_ = nh.subscribe(free_topic_, 1, &DynProbGridMapper::OnFree, this);
    sub_map_reset_ = nh.subscribe("/ydm/map_reset", 1, &DynProbGridMapper::OnMapReset, this);

    reset_octomap_client_ = nh.serviceClient<std_srvs::Empty>("/octomap_server/reset");

    pub_global_cost_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_costmap", 1, true);
    pub_global_static_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_static", 1, true);
    pub_global_dyn_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_dyn", 1, true);
    pub_global_cost_inflated_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_costmap_inflated", 1, true);
    pub_global_static_inflated_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_static_inflated", 1, true);
    pub_global_dyn_inflated_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/global_dyn_inflated", 1, true);
    pub_local_cost_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/local_costmap", 1, true);
    pub_local_cost_inflated_ = nh.advertise<nav_msgs::OccupancyGrid>("/ydm/local_costmap_inflated", 1, true);
    pub_frontiers_ = nh.advertise<visualization_msgs::MarkerArray>("/ydm/frontiers", 1, true);

    timer_ = nh.createTimer(ros::Duration(1.0 / std::max(0.5, update_rate_hz_)),
                            &DynProbGridMapper::OnTimer,
                            this);

    ROS_INFO_STREAM("[dynprob_grid_mapper] global_frame=" << global_gp_.frame_id << " res=" << global_gp_.resolution_m
                                                          << " size=" << global_gp_.size_m);
    ROS_INFO_STREAM("[dynprob_grid_mapper] local_frame=" << local_frame_ << " base_frame=" << base_frame_
                                                         << " res=" << local_resolution_m_ << " size=" << local_size_m_);
  }

 private:
  void InitGlobalGrid() {
    global_gp_.width = static_cast<int>(std::round(global_gp_.size_m / global_gp_.resolution_m));
    global_gp_.height = global_gp_.width;
    global_gp_.origin_x_m = -0.5 * global_gp_.size_m;
    global_gp_.origin_y_m = -0.5 * global_gp_.size_m;

    const size_t n = static_cast<size_t>(global_gp_.width) * static_cast<size_t>(global_gp_.height);
    static_logodds_.assign(n, 0.0f);
    observed_.assign(n, 0u);
    dyn_risk_.assign(n, 0.0f);
    last_update_ = ros::Time::now();
  }

  void OnStatic(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mu_);
    last_static_ = msg;
  }
  void OnStaticMap(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mu_);
    last_static_map_ = msg;
  }
  void OnDynamic(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mu_);
    last_dynamic_ = msg;
  }
  void OnFree(const sensor_msgs::PointCloud2ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mu_);
    last_free_ = msg;
  }

  void OnMapReset(const std_msgs::EmptyConstPtr&) {
    reset_requested_.store(true);
    use_static_map_once_.store(true);
  }

  bool LookupTransform(const std::string& target_frame,
                       const std::string& source_frame,
                       const ros::Time& stamp,
                       geometry_msgs::TransformStamped* out) {
    if (target_frame == source_frame) {
      out->header.stamp = stamp;
      out->header.frame_id = target_frame;
      out->child_frame_id = source_frame;
      out->transform.translation.x = 0.0;
      out->transform.translation.y = 0.0;
      out->transform.translation.z = 0.0;
      out->transform.rotation.x = 0.0;
      out->transform.rotation.y = 0.0;
      out->transform.rotation.z = 0.0;
      out->transform.rotation.w = 1.0;
      return true;
    }
    try {
      *out = tf_buffer_.lookupTransform(target_frame, source_frame, stamp, ros::Duration(0.2));
      return true;
    } catch (const tf2::TransformException& ex) {
      ROS_WARN_THROTTLE(2.0, "[dynprob_grid_mapper] TF lookup failed (%s<- %s): %s",
                        target_frame.c_str(),
                        source_frame.c_str(),
                        ex.what());
      return false;
    }
  }

  bool GetLocalOrigin(const ros::Time& stamp, double* ox, double* oy) {
    geometry_msgs::TransformStamped tf;
    if (!LookupTransform(local_frame_, base_frame_, stamp, &tf)) {
      // 退回到最新 TF，避免时间戳滞后引起的外推失败
      if (!LookupTransform(local_frame_, base_frame_, ros::Time(0), &tf)) return false;
    }
    const double x = tf.transform.translation.x;
    const double y = tf.transform.translation.y;
    *ox = x - 0.5 * local_size_m_;
    *oy = y - 0.5 * local_size_m_;
    return true;
  }

  void ApplyDynDecay(double dt) {
    if (dt <= 0.0) return;
    const double tau = std::max(1e-3, tau_dyn_s_);
    const float scale = static_cast<float>(std::exp(-dt / tau));
    for (float& v : dyn_risk_) v *= scale;
  }

  // Apply temporal decay to static occupancy to handle SLAM drift artifacts
  // Only decay OCCUPIED cells; keep FREE cells stable like a costmap.
  void ApplyStaticDecay(double dt) {
    if (dt <= 0.0 || tau_static_s_ <= 0.0) return;
    const float decay_amount = static_cast<float>(dt / tau_static_s_) * static_decay_rate_;
    const float l_neutral = 0.0f;  // log-odds of 0.5 probability
    for (size_t i = 0; i < static_logodds_.size(); ++i) {
      if (!observed_[i]) continue;
      float& l = static_logodds_[i];
      // Decay ONLY occupied cells towards neutral; keep free cells stable.
      if (l > l_neutral) {
        l = std::max(l_neutral, l - decay_amount);
      }
    }
  }

  static double NormalizeAngle(double a) {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }

  static double GetYaw(const geometry_msgs::Quaternion& q) {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  void IntegrateStatic(const sensor_msgs::PointCloud2& cloud,
                       const geometry_msgs::TransformStamped& tf_target_source) {
    // Minimal PointCloud2 reader: assumes fields x,y,z (float32) and rgb/rgba (float32) in data[3].
    const int point_step = cloud.point_step;
    const int row_step = cloud.row_step;
    const int width = cloud.width;
    const int height = cloud.height;
    if (point_step <= 0 || row_step <= 0 || width <= 0 || height <= 0) return;

    int off_x = -1, off_y = -1, off_z = -1, off_rgb = -1;
    for (const auto& f : cloud.fields) {
      if (f.name == "x") off_x = f.offset;
      else if (f.name == "y") off_y = f.offset;
      else if (f.name == "z") off_z = f.offset;
      else if (f.name == "rgb" || f.name == "rgba") off_rgb = f.offset;
    }
    if (off_x < 0 || off_y < 0 || off_z < 0 || off_rgb < 0) {
      ROS_WARN_THROTTLE(2.0, "[dynprob_grid_mapper] static cloud missing required fields");
      return;
    }

    const float l_hit = LogOdds(static_cast<float>(p_hit_));
    const float l_min = LogOdds(0.12f);
    const float l_max = LogOdds(0.97f);

    const tf2::Transform T = tf2::Transform(tf2::Quaternion(tf_target_source.transform.rotation.x,
                                                            tf_target_source.transform.rotation.y,
                                                            tf_target_source.transform.rotation.z,
                                                            tf_target_source.transform.rotation.w),
                                            tf2::Vector3(tf_target_source.transform.translation.x,
                                                         tf_target_source.transform.translation.y,
                                                         tf_target_source.transform.translation.z));

    for (int v = 0; v < height; ++v) {
      const uint8_t* row = &cloud.data[static_cast<size_t>(v) * static_cast<size_t>(row_step)];
      for (int u = 0; u < width; ++u) {
        const uint8_t* p = row + static_cast<size_t>(u) * static_cast<size_t>(point_step);
        float x = 0.f, y = 0.f, z = 0.f, rgb = 0.f;
        std::memcpy(&x, p + off_x, sizeof(float));
        std::memcpy(&y, p + off_y, sizeof(float));
        std::memcpy(&z, p + off_z, sizeof(float));
        std::memcpy(&rgb, p + off_rgb, sizeof(float));

        const double r = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
        if (max_range_m_ > 0.0 && r > max_range_m_) continue;

        uint8_t a = 255;
        ExtractAlphaFromFloat(rgb, &a);
        const double w_static = static_cast<double>(a) / 255.0;
        if (w_static < static_w_min_) continue;

        const tf2::Vector3 ps(x, y, z);
        const tf2::Vector3 pt = T * ps;

        // Height filtering: skip ground and ceiling points (MUST be before grid projection)
        if (pt.z() < obstacle_min_z_ || pt.z() > obstacle_max_z_) continue;

        int gx = 0, gy = 0;
        if (!WorldToGrid(global_gp_, pt.x(), pt.y(), &gx, &gy)) continue;
        const int idx = Index(global_gp_, gx, gy);

        const float w = static_cast<float>(w_static);
        float& l = static_logodds_[idx];
        l = std::max(l_min, std::min(l_max, l + w * l_hit));
        observed_[idx] = 1u;
      }
    }
  }

  void IntegrateDynamic(const sensor_msgs::PointCloud2& cloud,
                        const geometry_msgs::TransformStamped& tf_target_source) {
    const int point_step = cloud.point_step;
    const int row_step = cloud.row_step;
    const int width = cloud.width;
    const int height = cloud.height;
    if (point_step <= 0 || row_step <= 0 || width <= 0 || height <= 0) return;

    int off_x = -1, off_y = -1, off_z = -1;
    for (const auto& f : cloud.fields) {
      if (f.name == "x") off_x = f.offset;
      else if (f.name == "y") off_y = f.offset;
      else if (f.name == "z") off_z = f.offset;
    }
    if (off_x < 0 || off_y < 0 || off_z < 0) return;

    const tf2::Transform T = tf2::Transform(tf2::Quaternion(tf_target_source.transform.rotation.x,
                                                            tf_target_source.transform.rotation.y,
                                                            tf_target_source.transform.rotation.z,
                                                            tf_target_source.transform.rotation.w),
                                            tf2::Vector3(tf_target_source.transform.translation.x,
                                                         tf_target_source.transform.translation.y,
                                                         tf_target_source.transform.translation.z));

    for (int v = 0; v < height; ++v) {
      const uint8_t* row = &cloud.data[static_cast<size_t>(v) * static_cast<size_t>(row_step)];
      for (int u = 0; u < width; ++u) {
        const uint8_t* p = row + static_cast<size_t>(u) * static_cast<size_t>(point_step);
        float x = 0.f, y = 0.f, z = 0.f;
        std::memcpy(&x, p + off_x, sizeof(float));
        std::memcpy(&y, p + off_y, sizeof(float));
        std::memcpy(&z, p + off_z, sizeof(float));

        const double r = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
        if (max_range_m_ > 0.0 && r > max_range_m_) continue;

        const tf2::Vector3 ps(x, y, z);
        const tf2::Vector3 pt = T * ps;

        int gx = 0, gy = 0;
        if (!WorldToGrid(global_gp_, pt.x(), pt.y(), &gx, &gy)) continue;

        // Height filtering: skip ground and ceiling points
        if (pt.z() < obstacle_min_z_ || pt.z() > obstacle_max_z_) continue;
        const int idx = Index(global_gp_, gx, gy);
        dyn_risk_[idx] = std::max(dyn_risk_[idx], 1.0f);
        observed_[idx] = 1u;
      }
    }
  }

  void IntegrateFreeSpace(const sensor_msgs::PointCloud2& cloud,
                          const geometry_msgs::TransformStamped& tf_target_source) {
    const int point_step = cloud.point_step;
    const int row_step = cloud.row_step;
    const int width = cloud.width;
    const int height = cloud.height;
    if (point_step <= 0 || row_step <= 0 || width <= 0 || height <= 0) return;

    int off_x = -1, off_y = -1, off_z = -1;
    for (const auto& f : cloud.fields) {
      if (f.name == "x") off_x = f.offset;
      else if (f.name == "y") off_y = f.offset;
      else if (f.name == "z") off_z = f.offset;
    }
    if (off_x < 0 || off_y < 0 || off_z < 0) return;

    const float l_miss = LogOdds(static_cast<float>(p_miss_));
    const float l_min = LogOdds(0.12f);
    const float l_max = LogOdds(0.97f);

    const tf2::Transform T = tf2::Transform(tf2::Quaternion(tf_target_source.transform.rotation.x,
                                                            tf_target_source.transform.rotation.y,
                                                            tf_target_source.transform.rotation.z,
                                                            tf_target_source.transform.rotation.w),
                                            tf2::Vector3(tf_target_source.transform.translation.x,
                                                         tf_target_source.transform.translation.y,
                                                         tf_target_source.transform.translation.z));

    // Sensor origin in target frame (camera origin).
    const tf2::Vector3 origin = T * tf2::Vector3(0, 0, 0);
    int ox = 0, oy = 0;
    if (!WorldToGrid(global_gp_, origin.x(), origin.y(), &ox, &oy)) return;

    for (int v = 0; v < height; ++v) {
      const uint8_t* row = &cloud.data[static_cast<size_t>(v) * static_cast<size_t>(row_step)];
      for (int u = 0; u < width; ++u) {
        const uint8_t* p = row + static_cast<size_t>(u) * static_cast<size_t>(point_step);
        float x = 0.f, y = 0.f, z = 0.f;
        std::memcpy(&x, p + off_x, sizeof(float));
        std::memcpy(&y, p + off_y, sizeof(float));
        std::memcpy(&z, p + off_z, sizeof(float));

        const double r = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z);
        if (max_range_m_ > 0.0 && r > max_range_m_) continue;

        const tf2::Vector3 pt = T * tf2::Vector3(x, y, z);
        int gx = 0, gy = 0;
        if (!WorldToGrid(global_gp_, pt.x(), pt.y(), &gx, &gy)) continue;

        // Clear along ray, but STOP if we hit a high-occupancy STATIC obstacle
        // This prevents "wall penetration" while still allowing dynamic object clearing
        Bresenham(ox, oy, gx, gy, [&](int cx, int cy) -> bool {
          const int idx = Index(global_gp_, cx, cy);

          // Check if this cell is a STATIC obstacle (high occupancy + low dynamic risk)
          // Only stop ray for static walls, not for moved dynamic objects
          if (observed_[idx]) {
            const float p_occ = ProbFromLogOdds(static_logodds_[idx]);
            const float p_dyn = dyn_risk_[idx];

            // Stop ray if: high occupancy (>0.70) AND low dynamic risk (<0.30)
            // This means: likely a static wall, not a moved dynamic object
            if (p_occ > 0.70f && p_dyn < 0.30f) {
              return false;  // Stop ray - we hit a static wall
            }
          }

          float& l = static_logodds_[idx];
          l = std::max(l_min, std::min(l_max, l + l_miss));
          dyn_risk_[idx] = 0.0f;
          observed_[idx] = 1u;
          return true;  // Continue ray
        });
      }
    }
  }

  void BuildAndPublishGrids(const ros::Time& stamp) {
    nav_msgs::OccupancyGrid global_static;
    nav_msgs::OccupancyGrid global_dyn;
    nav_msgs::OccupancyGrid global_cost;
    nav_msgs::OccupancyGrid global_static_inflated;
    nav_msgs::OccupancyGrid global_dyn_inflated;
    nav_msgs::OccupancyGrid global_cost_inflated;

    global_static.header.stamp = stamp;
    global_static.header.frame_id = global_gp_.frame_id;
    global_static.info.resolution = global_gp_.resolution_m;
    global_static.info.width = global_gp_.width;
    global_static.info.height = global_gp_.height;
    global_static.info.origin.position.x = global_gp_.origin_x_m;
    global_static.info.origin.position.y = global_gp_.origin_y_m;
    global_static.info.origin.orientation.w = 1.0;

    global_dyn = global_static;
    global_cost = global_static;
    global_static_inflated = global_static;
    global_dyn_inflated = global_static;
    global_cost_inflated = global_static;

    const size_t n = static_logodds_.size();
    global_static.data.assign(n, -1);
    global_dyn.data.assign(n, -1);
    global_cost.data.assign(n, -1);
    global_static_inflated.data.assign(n, -1);
    global_dyn_inflated.data.assign(n, -1);
    global_cost_inflated.data.assign(n, -1);

    std::vector<uint8_t> static_occ(n, 0);
    std::vector<uint8_t> dyn_occ(n, 0);

    for (size_t i = 0; i < n; ++i) {
      if (!observed_[i]) continue;
      const float p_occ = ProbFromLogOdds(static_logodds_[i]);
      const float p_dyn = dyn_risk_[i];

      const int8_t occ = static_cast<int8_t>(ClampInt(static_cast<int>(std::lround(p_occ * 100.0f)), 0, 100));
      const int8_t dyn = static_cast<int8_t>(ClampInt(static_cast<int>(std::lround(p_dyn * 100.0f)), 0, 100));

      global_static.data[i] = occ;
      global_dyn.data[i] = dyn;

      int cost = 0;
      if (p_occ >= p_occ_th_) {
        cost = 100;
      } else if (p_occ <= p_free_th_) {
        cost = 0;
      } else {
        cost = 50;  // unknown-ish / uncertain band (observed but not confident)
      }
      cost = std::max(cost, static_cast<int>(std::lround(k_dyn_global_ * p_dyn)));
      cost = ClampInt(cost, 0, 100);
      global_cost.data[i] = static_cast<int8_t>(cost);

      if (p_occ >= p_occ_th_) {
        static_occ[i] = 1;
      }
      if (p_dyn >= dyn_block_th_) {
        dyn_occ[i] = 1;
      }
    }

    const double r_dyn_total = r_inflation_static_ + r_inflation_dyn_extra_;
    std::vector<float> dist_static = ComputeDistanceMap(global_gp_.width,
                                                        global_gp_.height,
                                                        global_gp_.resolution_m,
                                                        static_occ);
    std::vector<float> dist_dyn = ComputeDistanceMap(global_gp_.width,
                                                     global_gp_.height,
                                                     global_gp_.resolution_m,
                                                     dyn_occ);

    const int dyn_infl_cost = ClampInt(static_cast<int>(std::lround(k_dyn_global_ * dyn_block_th_)), 0, 100);
    for (size_t i = 0; i < n; ++i) {
      // 未观测区域：在 inflated 版本中设为 0 (可通行)，避免规划失败
      if (!observed_[i]) {
        global_static_inflated.data[i] = 0;
        global_dyn_inflated.data[i] = 0;
        global_cost_inflated.data[i] = 0;
        continue;
      }
      
      // 指数衰减膨胀：cost = lethal * exp(-decay_factor * distance)
      // 这提供从障碍物到自由空间的平滑成本梯度
      const float d_static = dist_static[i];
      const float d_dyn = dist_dyn[i];
      
      int static_infl_cost = 0;
      if (d_static <= r_inflation_static_ + 1e-3) {
        if (d_static < 1e-3) {
          static_infl_cost = inflation_cost_lethal_;  // 障碍物本身
        } else {
          // 指数衰减：距离越远成本越低
          const double decay = std::exp(-inflation_decay_factor_ * d_static / r_inflation_static_);
          static_infl_cost = ClampInt(static_cast<int>(std::lround(inflation_cost_lethal_ * decay)), 1, inflation_cost_lethal_ - 1);
        }
      }
      
      int dyn_infl_cost_cell = 0;
      if (d_dyn <= r_dyn_total + 1e-3) {
        if (d_dyn < 1e-3) {
          dyn_infl_cost_cell = dyn_infl_cost;
        } else {
          const double decay = std::exp(-inflation_decay_factor_ * d_dyn / r_dyn_total);
          dyn_infl_cost_cell = ClampInt(static_cast<int>(std::lround(dyn_infl_cost * decay)), 1, dyn_infl_cost - 1);
        }
      }

      global_static_inflated.data[i] = static_cast<int8_t>(static_infl_cost);
      global_dyn_inflated.data[i] = static_cast<int8_t>(dyn_infl_cost_cell);

      int cost = global_cost.data[i];
      cost = std::max(cost, static_infl_cost);
      cost = std::max(cost, dyn_infl_cost_cell);
      global_cost_inflated.data[i] = static_cast<int8_t>(ClampInt(cost, 0, 100));
    }

    pub_global_static_.publish(global_static);
    pub_global_dyn_.publish(global_dyn);
    pub_global_cost_.publish(global_cost);
    pub_global_static_inflated_.publish(global_static_inflated);
    pub_global_dyn_inflated_.publish(global_dyn_inflated);
    pub_global_cost_inflated_.publish(global_cost_inflated);

    PublishLocalCostmap(stamp, global_static, global_dyn);
    PublishFrontiers(global_static, stamp);
  }

  void PublishLocalCostmap(const ros::Time& stamp,
                           const nav_msgs::OccupancyGrid& global_static,
                           const nav_msgs::OccupancyGrid& global_dyn) {
    double ox = 0.0, oy = 0.0;
    if (!GetLocalOrigin(stamp, &ox, &oy)) return;

    GridParams lp;
    lp.frame_id = local_frame_;
    lp.resolution_m = local_resolution_m_;
    lp.size_m = local_size_m_;
    lp.width = static_cast<int>(std::round(lp.size_m / lp.resolution_m));
    lp.height = lp.width;
    lp.origin_x_m = ox;
    lp.origin_y_m = oy;

    nav_msgs::OccupancyGrid local_cost;
    nav_msgs::OccupancyGrid local_cost_inflated;
    local_cost.header.stamp = stamp;
    local_cost.header.frame_id = lp.frame_id;
    local_cost.info.resolution = lp.resolution_m;
    local_cost.info.width = lp.width;
    local_cost.info.height = lp.height;
    local_cost.info.origin.position.x = lp.origin_x_m;
    local_cost.info.origin.position.y = lp.origin_y_m;
    local_cost.info.origin.orientation.w = 1.0;
    local_cost_inflated = local_cost;

    const size_t n = static_cast<size_t>(lp.width) * static_cast<size_t>(lp.height);
    local_cost.data.assign(n, -1);
    local_cost_inflated.data.assign(n, -1);

    std::vector<uint8_t> local_static_occ(n, 0);
    std::vector<uint8_t> local_dyn_occ(n, 0);

    tf2::Transform T_global_local;
    T_global_local.setIdentity();
    if (global_gp_.frame_id != local_frame_) {
      geometry_msgs::TransformStamped tf_global_local;
      if (!LookupTransform(global_gp_.frame_id, local_frame_, stamp, &tf_global_local)) {
        if (!LookupTransform(global_gp_.frame_id, local_frame_, ros::Time(0), &tf_global_local)) {
          ROS_WARN_THROTTLE(2.0,
                            "[dynprob_grid_mapper] TF lookup failed (%s<- %s). Using identity; local map may misalign.",
                            global_gp_.frame_id.c_str(),
                            local_frame_.c_str());
        } else {
          T_global_local = tf2::Transform(tf2::Quaternion(tf_global_local.transform.rotation.x,
                                                          tf_global_local.transform.rotation.y,
                                                          tf_global_local.transform.rotation.z,
                                                          tf_global_local.transform.rotation.w),
                                          tf2::Vector3(tf_global_local.transform.translation.x,
                                                       tf_global_local.transform.translation.y,
                                                       tf_global_local.transform.translation.z));
        }
      } else {
        T_global_local = tf2::Transform(tf2::Quaternion(tf_global_local.transform.rotation.x,
                                                        tf_global_local.transform.rotation.y,
                                                        tf_global_local.transform.rotation.z,
                                                        tf_global_local.transform.rotation.w),
                                        tf2::Vector3(tf_global_local.transform.translation.x,
                                                     tf_global_local.transform.translation.y,
                                                     tf_global_local.transform.translation.z));
      }
    }

    // Sample global grids into local window (cheap, consistent).
    for (int y = 0; y < lp.height; ++y) {
      for (int x = 0; x < lp.width; ++x) {
        double wx = 0.0, wy = 0.0;
        GridToWorldCenter(lp, x, y, &wx, &wy);
        const tf2::Vector3 pl(wx, wy, 0.0);
        const tf2::Vector3 pg = T_global_local * pl;
        int gx = 0, gy = 0;
        if (!WorldToGrid(global_gp_, pg.x(), pg.y(), &gx, &gy)) continue;
        const int gi = Index(global_gp_, gx, gy);
        const int li = y * lp.width + x;

        if (!observed_[gi]) {
          local_cost.data[li] = static_cast<int8_t>(ClampInt(local_unknown_cost_, 0, 100));
          local_cost_inflated.data[li] = local_cost.data[li];
          continue;
        }

        const float p_occ = ProbFromLogOdds(static_logodds_[gi]);
        const float p_dyn = dyn_risk_[gi];

        int cost = 0;
        if (p_occ >= p_occ_th_) cost = 100;
        else if (p_occ <= p_free_th_) cost = 0;
        else cost = 50;

        if (p_dyn >= dyn_block_th_) cost = 100;

        local_cost.data[li] = static_cast<int8_t>(ClampInt(cost, 0, 100));

        if (p_occ >= p_occ_th_) {
          local_static_occ[li] = 1;
        }
        if (p_dyn >= dyn_block_th_) {
          local_dyn_occ[li] = 1;
        }
      }
    }

    // Clear a small disk around the robot to avoid self-occlusion blocking motion.
    if (local_clear_radius_m_ > 0.0) {
      geometry_msgs::TransformStamped tf_base;
      if (!LookupTransform(local_frame_, base_frame_, stamp, &tf_base)) {
        (void)LookupTransform(local_frame_, base_frame_, ros::Time(0), &tf_base);
      }
      const double bx = tf_base.transform.translation.x;
      const double by = tf_base.transform.translation.y;
      int bxi = 0, byi = 0;
      if (WorldToGrid(lp, bx, by, &bxi, &byi)) {
        const int rc = static_cast<int>(std::ceil(local_clear_radius_m_ / lp.resolution_m));
        const int xmin = std::max(0, bxi - rc);
        const int xmax = std::min(lp.width - 1, bxi + rc);
        const int ymin = std::max(0, byi - rc);
        const int ymax = std::min(lp.height - 1, byi + rc);
        const double r2 = local_clear_radius_m_ * local_clear_radius_m_;
        for (int y = ymin; y <= ymax; ++y) {
          for (int x = xmin; x <= xmax; ++x) {
            double wx = 0.0, wy = 0.0;
            GridToWorldCenter(lp, x, y, &wx, &wy);
            const double dx = wx - bx;
            const double dy = wy - by;
            if (dx * dx + dy * dy > r2) continue;
            const int li = y * lp.width + x;
            local_cost.data[li] = 0;
            local_cost_inflated.data[li] = 0;
            local_static_occ[li] = 0;
            local_dyn_occ[li] = 0;
          }
        }
      }
    }

    const double r_dyn_total = r_inflation_static_ + r_inflation_dyn_extra_;
    std::vector<float> dist_static = ComputeDistanceMap(lp.width, lp.height, lp.resolution_m, local_static_occ);
    std::vector<float> dist_dyn = ComputeDistanceMap(lp.width, lp.height, lp.resolution_m, local_dyn_occ);

    for (size_t i = 0; i < n; ++i) {
      // 未观测区域设为可通行
      if (local_cost.data[i] < 0) {
        local_cost_inflated.data[i] = 0;
        continue;
      }
      
      const float d_static = dist_static[i];
      const float d_dyn = dist_dyn[i];
      
      int static_infl_cost = 0;
      if (d_static <= r_inflation_static_ + 1e-3) {
        if (d_static < 1e-3) {
          static_infl_cost = inflation_cost_lethal_;
        } else {
          const double decay = std::exp(-inflation_decay_factor_ * d_static / r_inflation_static_);
          static_infl_cost = ClampInt(static_cast<int>(std::lround(inflation_cost_lethal_ * decay)), 1, inflation_cost_lethal_ - 1);
        }
      }
      
      int dyn_infl_cost_cell = 0;
      if (d_dyn <= r_dyn_total + 1e-3) {
        if (d_dyn < 1e-3) {
          dyn_infl_cost_cell = inflation_cost_lethal_;
        } else {
          const double decay = std::exp(-inflation_decay_factor_ * d_dyn / r_dyn_total);
          dyn_infl_cost_cell = ClampInt(static_cast<int>(std::lround(inflation_cost_lethal_ * decay)), 1, inflation_cost_lethal_ - 1);
        }
      }
      
      int cost = local_cost.data[i];
      cost = std::max(cost, static_infl_cost);
      cost = std::max(cost, dyn_infl_cost_cell);
      local_cost_inflated.data[i] = static_cast<int8_t>(ClampInt(cost, 0, 100));
    }

    pub_local_cost_.publish(local_cost);
    pub_local_cost_inflated_.publish(local_cost_inflated);
  }

  void PublishFrontiers(const nav_msgs::OccupancyGrid& global_static, const ros::Time& stamp) {
    visualization_msgs::MarkerArray arr;
    visualization_msgs::Marker mk;
    mk.header.stamp = stamp;
    mk.header.frame_id = global_gp_.frame_id;
    mk.ns = "frontiers";
    mk.id = 0;
    mk.type = visualization_msgs::Marker::POINTS;
    mk.action = visualization_msgs::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.scale.x = global_gp_.resolution_m;
    mk.scale.y = global_gp_.resolution_m;
    mk.color.r = 0.1f;
    mk.color.g = 0.8f;
    mk.color.b = 0.2f;
    mk.color.a = 1.0f;

    const int w = global_gp_.width;
    const int h = global_gp_.height;
    const auto& data = global_static.data;

    auto is_unknown = [&](int x, int y) -> bool {
      const int i = y * w + x;
      return data[i] < 0;
    };
    auto is_free = [&](int x, int y) -> bool {
      const int i = y * w + x;
      const int8_t v = data[i];
      return v >= 0 && v < static_cast<int8_t>(std::lround(p_free_th_ * 100.0));
    };

    for (int y = 1; y < h - 1; ++y) {
      for (int x = 1; x < w - 1; ++x) {
        if (!is_free(x, y)) continue;
        bool has_unknown = false;
        for (int dy = -1; dy <= 1 && !has_unknown; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            if (is_unknown(x + dx, y + dy)) {
              has_unknown = true;
              break;
            }
          }
        }
        if (!has_unknown) continue;

        geometry_msgs::Point p;
        GridToWorldCenter(global_gp_, x, y, &p.x, &p.y);
        p.z = 0.0;
        mk.points.push_back(p);
      }
    }

    arr.markers.push_back(mk);
    pub_frontiers_.publish(arr);
  }

  void OnTimer(const ros::TimerEvent& ev) {
    sensor_msgs::PointCloud2ConstPtr static_msg;
    sensor_msgs::PointCloud2ConstPtr static_map_msg;
    sensor_msgs::PointCloud2ConstPtr dynamic_msg;
    sensor_msgs::PointCloud2ConstPtr free_msg;
    {
      std::lock_guard<std::mutex> lock(mu_);
      static_msg = last_static_;
      static_map_msg = last_static_map_;
      dynamic_msg = last_dynamic_;
      free_msg = last_free_;
    }

    bool did_reset = false;
    if (reset_requested_.exchange(false)) {
      ROS_WARN("[dynprob_grid_mapper] Map reset requested, clearing grids.");
      InitGlobalGrid();
      last_static_stamp_ = ros::Time(0);
      last_dynamic_stamp_ = ros::Time(0);
      last_free_stamp_ = ros::Time(0);
      did_reset = true;
    }

    if (did_reset) {
      std_srvs::Empty srv;
      if (reset_octomap_client_.exists() || reset_octomap_client_.waitForExistence(ros::Duration(0.1))) {
        if (!reset_octomap_client_.call(srv)) {
          ROS_WARN_THROTTLE(2.0, "[dynprob_grid_mapper] Failed to call /octomap_server/reset");
        }
      } else {
        ROS_WARN_THROTTLE(2.0, "[dynprob_grid_mapper] /octomap_server/reset not available");
      }
    }

    if (use_static_map_once_.load() && static_map_msg) {
      static_msg = static_map_msg;
      dynamic_msg.reset();
      free_msg.reset();
      use_static_map_once_.store(false);
    }

    if (strict_time_sync_) {
      std::vector<ros::Time> stamps;
      stamps.reserve(3);
      auto push_stamp = [&stamps](const sensor_msgs::PointCloud2ConstPtr& msg) {
        if (!msg) return;
        if (msg->header.stamp.isZero()) {
          stamps.clear();
          stamps.push_back(ros::Time(0));
          return;
        }
        stamps.push_back(msg->header.stamp);
      };
      push_stamp(static_msg);
      push_stamp(dynamic_msg);
      push_stamp(free_msg);

      if (!stamps.empty() && stamps[0].isZero()) {
        BuildAndPublishGrids(ros::Time::now());
        return;
      }
      if (stamps.size() > 1) {
        ros::Time min_t = stamps[0];
        ros::Time max_t = stamps[0];
        for (const auto& t : stamps) {
          if (t < min_t) min_t = t;
          if (t > max_t) max_t = t;
        }
        if ((max_t - min_t).toSec() > max_time_skew_) {
          BuildAndPublishGrids(ros::Time::now());
          return;
        }
      }
    }

    if (!static_msg && !dynamic_msg && !free_msg) {
      if (did_reset) {
        BuildAndPublishGrids(ros::Time::now());
      }
      return;
    }

    // Only integrate when we actually receive a new cloud stamp. Re-integrating
    // the same stale cloud with a newer TF smears obstacles across the map.
    auto is_new_stamp = [](const sensor_msgs::PointCloud2ConstPtr& msg, ros::Time* last_stamp) {
      if (!msg) return false;
      const ros::Time stamp = msg->header.stamp;
      if (!last_stamp->isZero() && !stamp.isZero() && stamp + ros::Duration(1.0) < *last_stamp) {
        // Sim time likely jumped backwards; reset the guard.
        *last_stamp = ros::Time(0);
      }
      if (stamp.isZero()) {
        if (last_stamp->isZero()) {
          *last_stamp = ros::Time::now();
          return true;
        }
        return false;
      }
      if (last_stamp->isZero() || stamp > *last_stamp) {
        *last_stamp = stamp;
        return true;
      }
      return false;
    };

    const bool static_new = is_new_stamp(static_msg, &last_static_stamp_);
    const bool dynamic_new = is_new_stamp(dynamic_msg, &last_dynamic_stamp_);
    const bool free_new = is_new_stamp(free_msg, &last_free_stamp_);

    if (!static_new && !dynamic_new && !free_new) {
      BuildAndPublishGrids(ros::Time::now());
      return;
    }

    // Keep all processing time-consistent with the incoming data stamp for TF correctness.
    ros::Time stamp;
    auto consider_stamp = [&stamp](const sensor_msgs::PointCloud2ConstPtr& msg) {
      if (!msg) return;
      const ros::Time s = msg->header.stamp;
      if (s.isZero()) return;
      if (stamp.isZero() || s > stamp) stamp = s;
    };
    consider_stamp(static_msg);
    consider_stamp(dynamic_msg);
    consider_stamp(free_msg);
    const ros::Time now = ros::Time::now();
    if (stamp.isZero()) {
      if (strict_time_sync_) {
        BuildAndPublishGrids(now);
        return;
      }
      stamp = now;
    } else if (stale_stamp_sec_ > 0.0 && (now - stamp).toSec() > stale_stamp_sec_) {
      if (strict_time_sync_) {
        ROS_WARN_THROTTLE(2.0,
                          "[dynprob_grid_mapper] Cloud stamp stale by %.2fs, skipping integration",
                          (now - stamp).toSec());
        BuildAndPublishGrids(now);
        return;
      }
      ROS_WARN_THROTTLE(2.0,
                        "[dynprob_grid_mapper] Cloud stamp stale by %.2fs, using ros::Time::now() for TF",
                        (now - stamp).toSec());
      stamp = now;
    }

    const double dt = (ev.current_expected - last_update_).toSec();
    last_update_ = ev.current_expected;
    ApplyDynDecay(dt);
    ApplyStaticDecay(dt);  // Decay static occupancy to handle SLAM drift

    const std::string source_frame = (static_msg ? static_msg->header.frame_id
                                                 : (dynamic_msg ? dynamic_msg->header.frame_id : free_msg->header.frame_id));

    geometry_msgs::TransformStamped tf_global;
    if (!LookupTransform(global_gp_.frame_id, source_frame, stamp, &tf_global)) return;

    if (enable_extrinsic_correction_) {
      tf2::Quaternion q_orig;
      tf2::fromMsg(tf_global.transform.rotation, q_orig);
      tf2::Quaternion q_corr;
      q_corr.setRPY(sensor_rpy_roll_, sensor_rpy_pitch_, sensor_rpy_yaw_);
      tf2::Quaternion q_fixed = q_orig * q_corr;
      q_fixed.normalize();
      tf_global.transform.rotation = tf2::toMsg(q_fixed);
    }

    if (max_yaw_rate_ > 0.0) {
      geometry_msgs::TransformStamped tf_base_global;
      if (!LookupTransform(global_gp_.frame_id, base_frame_, stamp, &tf_base_global)) {
        if (strict_time_sync_) {
          BuildAndPublishGrids(now);
          return;
        }
        (void)LookupTransform(global_gp_.frame_id, base_frame_, ros::Time(0), &tf_base_global);
      }
      const double yaw = GetYaw(tf_base_global.transform.rotation);
      if (!last_yaw_stamp_.isZero()) {
        const double dt_yaw = (stamp - last_yaw_stamp_).toSec();
        if (dt_yaw > 1e-3) {
          const double yaw_rate = std::abs(NormalizeAngle(yaw - last_yaw_)) / dt_yaw;
          if (yaw_rate > max_yaw_rate_) {
            last_yaw_ = yaw;
            last_yaw_stamp_ = stamp;
            BuildAndPublishGrids(stamp);
            return;
          }
        }
      }
      last_yaw_ = yaw;
      last_yaw_stamp_ = stamp;
    }

    if (static_msg && static_new) IntegrateStatic(*static_msg, tf_global);
    if (dynamic_msg && dynamic_new) IntegrateDynamic(*dynamic_msg, tf_global);
    if (free_msg && free_new) IntegrateFreeSpace(*free_msg, tf_global);

    // Ensure the robot's vicinity is treated as observed free space in the global grid.
    // This prevents unknown-space constraints from rejecting all plans near the start.
    if (global_clear_radius_m_ > 0.0) {
      geometry_msgs::TransformStamped tf_base_global;
      if (!LookupTransform(global_gp_.frame_id, base_frame_, stamp, &tf_base_global)) {
        (void)LookupTransform(global_gp_.frame_id, base_frame_, ros::Time(0), &tf_base_global);
      }
      const double bx = tf_base_global.transform.translation.x;
      const double by = tf_base_global.transform.translation.y;
      int bxi = 0, byi = 0;
      if (WorldToGrid(global_gp_, bx, by, &bxi, &byi)) {
        const int rc = static_cast<int>(std::ceil(global_clear_radius_m_ / global_gp_.resolution_m));
        const int xmin = std::max(0, bxi - rc);
        const int xmax = std::min(global_gp_.width - 1, bxi + rc);
        const int ymin = std::max(0, byi - rc);
        const int ymax = std::min(global_gp_.height - 1, byi + rc);
        const double r2 = global_clear_radius_m_ * global_clear_radius_m_;
        const float l_free = LogOdds(0.12f);
        for (int y = ymin; y <= ymax; ++y) {
          for (int x = xmin; x <= xmax; ++x) {
            double wx = 0.0, wy = 0.0;
            GridToWorldCenter(global_gp_, x, y, &wx, &wy);
            const double dx = wx - bx;
            const double dy = wy - by;
            if (dx * dx + dy * dy > r2) continue;
            const int gi = Index(global_gp_, x, y);
            static_logodds_[gi] = l_free;
            dyn_risk_[gi] = 0.0f;
            observed_[gi] = 1u;
          }
        }
      }
    }

    BuildAndPublishGrids(stamp);
  }

 private:
  std::mutex mu_;
  sensor_msgs::PointCloud2ConstPtr last_static_;
  sensor_msgs::PointCloud2ConstPtr last_static_map_;
  sensor_msgs::PointCloud2ConstPtr last_dynamic_;
  sensor_msgs::PointCloud2ConstPtr last_free_;
  std::atomic<bool> reset_requested_{false};
  std::atomic<bool> use_static_map_once_{false};
  ros::Time last_static_stamp_;
  ros::Time last_dynamic_stamp_;
  ros::Time last_free_stamp_;

  std::string static_topic_;
  std::string static_map_topic_;
  std::string dynamic_topic_;
  std::string free_topic_;

  GridParams global_gp_;
  std::vector<float> static_logodds_;
  std::vector<uint8_t> observed_;
  std::vector<float> dyn_risk_;
  ros::Time last_update_;
  double last_yaw_ = 0.0;
  ros::Time last_yaw_stamp_;

  std::string local_frame_;
  std::string base_frame_;
  double local_resolution_m_ = 0.05;
  double local_size_m_ = 20.0;
  double local_clear_radius_m_ = 0.35;
  double global_clear_radius_m_ = 0.8;

  double update_rate_hz_ = 5.0;
  double stale_stamp_sec_ = 2.0;
  int local_unknown_cost_ = 0;
  bool strict_time_sync_ = true;
  double max_time_skew_ = 0.05;
  double max_yaw_rate_ = 0.8;
  bool enable_extrinsic_correction_ = false;
  double sensor_rpy_roll_ = 0.0;
  double sensor_rpy_pitch_ = 0.0;
  double sensor_rpy_yaw_ = 0.0;
  double static_w_min_ = 0.30;
  double p_hit_ = 0.70;
  double p_miss_ = 0.40;
  double p_occ_th_ = 0.65;
  double p_free_th_ = 0.35;
  double max_range_m_ = 8.0;
  double obstacle_min_z_ = 0.15;  // Height filtering: min Z in world frame
  double obstacle_max_z_ = 2.0;   // Height filtering: max Z in world frame

  double tau_dyn_s_ = 2.0;
  double dyn_block_th_ = 0.65;
  double k_dyn_global_ = 50.0;
  double tau_static_s_ = 10.0;      // Static occupancy decay time constant
  double static_decay_rate_ = 0.3;  // Log-odds decay rate per tau_static
  double r_inflation_static_ = 0.35;
  double r_inflation_dyn_extra_ = 0.10;
  int inflation_cost_lethal_ = 100;
  double inflation_decay_factor_ = 3.0;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  ros::Subscriber sub_static_;
  ros::Subscriber sub_static_map_;
  ros::Subscriber sub_dynamic_;
  ros::Subscriber sub_free_;
  ros::Subscriber sub_map_reset_;
  ros::ServiceClient reset_octomap_client_;

  ros::Publisher pub_global_cost_;
  ros::Publisher pub_global_static_;
  ros::Publisher pub_global_dyn_;
  ros::Publisher pub_global_cost_inflated_;
  ros::Publisher pub_global_static_inflated_;
  ros::Publisher pub_global_dyn_inflated_;
  ros::Publisher pub_local_cost_;
  ros::Publisher pub_local_cost_inflated_;
  ros::Publisher pub_frontiers_;

  ros::Timer timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "dynprob_grid_mapper");
  DynProbGridMapper node;
  ros::spin();
  return 0;
}
