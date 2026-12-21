#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <octomap/OcTree.h>
#include <octomap/OcTreeKey.h>
#include <octomap/octomap.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{

using KeyFloatMap = std::unordered_map<octomap::OcTreeKey, float, octomap::OcTreeKey::KeyHash>;

// 2D (x, y) voxel-column key used as the persistent LiDAR guideline map
struct Cell2D
{
  octomap::key_type x;
  octomap::key_type y;

  bool operator==(const Cell2D & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct Cell2DHash
{
  size_t operator()(const Cell2D & c) const noexcept
  {
    const size_t h1 = std::hash<octomap::key_type>{}(c.x);
    const size_t h2 = std::hash<octomap::key_type>{}(c.y);
    return h1 ^ (h2 + static_cast<size_t>(0x9e3779b9) + (h1 << 6) + (h1 >> 2));
  }
};

using Cell2DFloatMap = std::unordered_map<Cell2D, float, Cell2DHash>;

enum class LidarCellState
{
  Unknown,
  Free,
  Occupied
};

 // Map a height value to an RGB rainbow color
std_msgs::msg::ColorRGBA heightToColor(double z, double z_min, double z_max, float alpha = 1.0f)
{
  std_msgs::msg::ColorRGBA color;
  color.a = alpha;

  const double span = std::max(1e-6, z_max - z_min);
  const double h = std::min(1.0, std::max(0.0, (z - z_min) / span));

  // rainbow sweep (blue -> cyan -> green -> yellow -> red)
  const double s = 1.0;
  const double v = 1.0;
  const double hue = (1.0 - h) * 4.0;  // 4.0 = blue, 0.0 = red
  const int sector = static_cast<int>(std::floor(hue));
  const double f = hue - sector;
  const double p = v * (1.0 - s);
  const double q = v * (1.0 - s * f);
  const double t = v * (1.0 - s * (1.0 - f));

  double r = v, g = t, b = p;
  switch (sector) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    default: r = v; g = p; b = q; break;
  }

  color.r = static_cast<float>(r);
  color.g = static_cast<float>(g);
  color.b = static_cast<float>(b);
  return color;
}

// transform a point to an octomap::point3d 
octomap::point3d transformPoint(const tf2::Transform & tf, double x, double y, double z)
{
  const tf2::Vector3 p = tf * tf2::Vector3(x, y, z);
  return octomap::point3d(
    static_cast<float>(p.x()),
    static_cast<float>(p.y()),
    static_cast<float>(p.z()));
}
}  // namespace

class BayesianOctomapFusionNode : public rclcpp::Node
{
public:
  BayesianOctomapFusionNode() : Node("bayesian_octomap_fusion")
  {
    // Frame and topic parameters
    map_frame_          = declare_parameter<std::string>("map_frame", "map");
    scan_topic_         = declare_parameter<std::string>("scan_topic", "/scan_filtered");
    ultrasonic_names_   = declare_parameter<std::vector<std::string>>(
      "ultrasonic_sensor_names",
      {
        "us_top_left",    "us_top_right",
        "us_mid_1_left",  "us_mid_1_right",
        "us_mid_2_left",  "us_mid_2_right",
        "us_bot_left",    "us_bot_right"
      });

    // OctoMap & clamping parameters (Paper Eq. 20-22)
    resolution_                     = declare_parameter<double>("resolution", 0.05);
    const double clamping_min_p     = declare_parameter<double>("clamping_min_prob", 0.1192);
    const double clamping_max_p     = declare_parameter<double>("clamping_max_prob", 0.971);
    const double occupancy_thres_p  = declare_parameter<double>("occupancy_threshold_prob", 0.5);

    // Synchronization parameters (Paper Fig. 10)
    sync_slop_sec_  = declare_parameter<double>("sync_slop_sec", 0.15);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.05);

    // 2D LiDAR Inverse Sensor Model parameters (Paper Fig. 8)
    lidar_p_occ_          = declare_parameter<double>("lidar_p_occ", 0.70);
    lidar_p_free_         = declare_parameter<double>("lidar_p_free", 0.40);
    lidar_min_range_      = declare_parameter<double>("lidar_min_range", 0.06);
    lidar_max_range_      = declare_parameter<double>("lidar_max_range", 10.0);
    lidar_free_max_range_ = declare_parameter<double>("lidar_free_max_range", 8.0);

    // 3D Ultrasonic Inverse Sensor Model parameters (Paper Fig. 9, Eq. 23-24)
    us_p_occ_                 = declare_parameter<double>("us_p_occ", 0.70);
    us_p_free_                = declare_parameter<double>("us_p_free", 0.40);
    us_min_range_             = declare_parameter<double>("us_min_range", 0.02);
    us_max_range_             = declare_parameter<double>("us_max_range", 1.0);
    us_cone_sigma_rad_        = declare_parameter<double>("us_cone_sigma_rad", 0.12);
    us_enable_cone_sampling_  = declare_parameter<bool>("us_enable_cone_sampling", true);

    // LiDAR-guided ultrasonic fusion parameters
    enable_lidar_guidance_             = declare_parameter<bool>("enable_lidar_guidance", true);
    lidar_guide_neighbor_radius_cells_ = declare_parameter<int>("lidar_guide_neighbor_radius_cells", 2);
    us_weight_free_on_lidar_occ_       = declare_parameter<double>("us_weight_free_on_lidar_occ", 0.0);
    us_weight_occ_on_lidar_occ_        = declare_parameter<double>("us_weight_occ_on_lidar_occ", 1.0);
    us_weight_occ_near_lidar_occ_      = declare_parameter<double>("us_weight_occ_near_lidar_occ", 0.15);
    us_weight_occ_on_lidar_free_       = declare_parameter<double>("us_weight_occ_on_lidar_free", 0.50);
    us_cone_bleed_weight_              = declare_parameter<double>("us_cone_bleed_weight", 0.15);

    // Visualization & 2D projection parameters
    publish_rate_hz_        = declare_parameter<double>("publish_rate_hz", 2.0);
    prune_every_n_updates_  = declare_parameter<int>("prune_every_n_updates", 10);
    color_min_z_            = declare_parameter<double>("color_min_z", 0.0);
    color_max_z_            = declare_parameter<double>("color_max_z", 1.0);
    projected_min_z_        = declare_parameter<double>("projected_min_z", 0.04);
    projected_max_z_        = declare_parameter<double>("projected_max_z", 1.20);

    // Precompute log-odds values: l(m|z) = ln(p / (1 - p))
    l_lidar_occ_  = octomap::logodds(static_cast<float>(lidar_p_occ_));
    l_lidar_free_ = octomap::logodds(static_cast<float>(lidar_p_free_));
    l_us_occ_     = octomap::logodds(static_cast<float>(us_p_occ_));
    l_us_free_    = octomap::logodds(static_cast<float>(us_p_free_));
    l_clamp_min_  = octomap::logodds(static_cast<float>(clamping_min_p));
    l_clamp_max_  = octomap::logodds(static_cast<float>(clamping_max_p));
    l_occ_thres_  = octomap::logodds(static_cast<float>(occupancy_thres_p));

    // Initialize OctoMap OcTree
    tree_ = std::make_unique<octomap::OcTree>(resolution_);
    tree_->setClampingThresMin(clamping_min_p);
    tree_->setClampingThresMax(clamping_max_p);
    tree_->setOccupancyThres(occupancy_thres_p);
    tree_->setProbHit(lidar_p_occ_);
    tree_->setProbMiss(lidar_p_free_);

    // TF2 listener with CreateTimerROS so timeouts work properly under sim time
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(), get_node_timers_interface());
    tf_buffer_->setCreateTimerInterface(timer_interface);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Publishers
    auto map_qos          = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    occupied_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/occupied_cells_vis_array", map_qos);
    free_markers_pub_     = create_publisher<visualization_msgs::msg::MarkerArray>("/free_cells_vis_array", 1);
    centers_cloud_pub_    = create_publisher<sensor_msgs::msg::PointCloud2>("/octomap_point_cloud_centers", 1);
    projected_map_pub_    = create_publisher<nav_msgs::msg::OccupancyGrid>("/fused_map_2d", map_qos);           // TO BE SEEN IF REALLY NEEDED

    // Keep sensor callbacks separate from the default group (/clock, timers, services)
    // so TF waits in scanCallback cannot starve /clock updates or service calls.
    scan_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    us_cb_group_   = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions scan_sub_opts;
    scan_sub_opts.callback_group = scan_cb_group_;
    rclcpp::SubscriptionOptions us_sub_opts;
    us_sub_opts.callback_group = us_cb_group_;

    // Subscriptions
    auto sensor_qos = rclcpp::SensorDataQoS();
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, sensor_qos,
      std::bind(&BayesianOctomapFusionNode::scanCallback, this, std::placeholders::_1),
      scan_sub_opts);

    for (const auto & name : ultrasonic_names_) {
      const std::string topic = "/ultrasonic/" + name;
      us_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
        topic, sensor_qos,
        [this, name](const sensor_msgs::msg::Range::SharedPtr msg) {
          this->ultrasonicCallback(msg, name);
        },
        us_sub_opts));
    }

    // Periodic publishing of Octomap outputs, use system time
    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, publish_rate_hz_));
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&BayesianOctomapFusionNode::publishMapOutputs, this));

    RCLCPP_INFO(
      get_logger(),
      "BayesianOctomapFusion initialized (res=%.3fm, frame=%s, %zu US sensors, "
      "LiDAR[hit=%.2f, miss=%.2f], US[hit=%.2f, miss=%.2f], "
      "lidar_guidance=%s [radius=%d, free_on_occ=%.2f, occ_on_occ=%.2f, "
      "occ_near_occ=%.2f, occ_on_free=%.2f, cone_bleed=%.2f])",
      resolution_, map_frame_.c_str(), ultrasonic_names_.size(),
      lidar_p_occ_, lidar_p_free_, us_p_occ_, us_p_free_,
      enable_lidar_guidance_ ? "on" : "off",
      lidar_guide_neighbor_radius_cells_,
      us_weight_free_on_lidar_occ_,
      us_weight_occ_on_lidar_occ_,
      us_weight_occ_near_lidar_occ_,
      us_weight_occ_on_lidar_free_,
      us_cone_bleed_weight_);
  }

private:
  struct UltrasonicSample
  {
    sensor_msgs::msg::Range::SharedPtr msg;
    bool consumed{false};
  };

  // Ultrasonic callback
  void ultrasonicCallback(const sensor_msgs::msg::Range::SharedPtr msg, const std::string & name)
  {
    std::lock_guard<std::mutex> lock(us_mutex_);
    latest_us_[name] = UltrasonicSample{msg, false};
  }

  // retreive the transform from source_frame to map_frame_ at the given timestamp
  bool lookupTransform(const std::string & source_frame, const rclcpp::Time & stamp, tf2::Transform & out_tf)
  {
    std::string err_msg;
    try {
      // check tf availability 
      if (!tf_buffer_->canTransform(map_frame_, source_frame, stamp, tf2::durationFromSec(tf_timeout_sec_), &err_msg))
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "TF not ready (%s -> %s): %s",
          map_frame_.c_str(), source_frame.c_str(), err_msg.c_str());
        return false;
      }
      const auto tf_msg = tf_buffer_->lookupTransform(map_frame_, source_frame, stamp);
      tf2::fromMsg(tf_msg.transform, out_tf);
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "TF lookup (%s -> %s) failed: %s", map_frame_.c_str(), source_frame.c_str(), ex.what());
      return false;
    }
  }

  // Lidar ISM calculation for later Bayesian processing.
  // Also outputs raw occupied/free key sets for the persistent 2D LiDAR reference map.
  void accumulateLidarISM(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan,
    const tf2::Transform & tf_map_laser,
    KeyFloatMap & lidar_delta,
    octomap::KeySet & occ_keys,
    octomap::KeySet & free_keys)
  {
    const octomap::point3d origin = transformPoint(tf_map_laser, 0.0, 0.0, 0.0);
    const double effective_min    = std::max<double>(scan->range_min, lidar_min_range_);
    const double effective_max    = std::min<double>(scan->range_max, lidar_max_range_);
    const double free_max         = std::min<double>(effective_max, lidar_free_max_range_);

    octomap::KeyRay ray;
    double angle = scan->angle_min;
    for (const float range_val : scan->ranges) {
      // calculate each ray's coordinates
      const double r  = static_cast<double>(range_val);
      const double cx = std::cos(angle);
      const double cy = std::sin(angle);
      angle += scan->angle_increment;

      // check if ray is valid and hits sth, if it does then every key along the ray is free space and endpoint is occupied
      if (std::isfinite(r) && r >= effective_min && r <= effective_max) {
        const octomap::point3d endpoint = transformPoint(tf_map_laser, r * cx, r * cy, 0.0);
        if (tree_->computeRayKeys(origin, endpoint, ray)) { 
          for (const auto & k : ray) {
            free_keys.insert(k);
          }
        }
        octomap::OcTreeKey end_key;
        if (tree_->coordToKeyChecked(endpoint, end_key)) {
          occ_keys.insert(end_key);
        }

      // if ray is valid but does not hit sth, then every key along the ray is free space
      } else if (std::isinf(r) && r > 0.0) {
        const octomap::point3d far_point = transformPoint(tf_map_laser, free_max * cx, free_max * cy, 0.0);
        if (tree_->computeRayKeys(origin, far_point, ray)) {
          for (const auto & k : ray) {
            free_keys.insert(k);
          }
        }
      }
    }

    // // occupied keys take precedence over free keys
    for (const auto & k : free_keys) {
      if (occ_keys.find(k) == occ_keys.end()) {
        lidar_delta[k] = l_lidar_free_;
      }
    }
    for (const auto & k : occ_keys) {
      lidar_delta[k] = l_lidar_occ_;
    }
  }

  // Update persistent 2D (x, y) LiDAR reference map (only accessed from scan_cb_group_).
  void updateLidarReferenceMap(const octomap::KeySet & occ_keys, const octomap::KeySet & free_keys)
  {
    Cell2DFloatMap scan_delta;
    for (const auto & k : free_keys) {
      scan_delta[Cell2D{k.k[0], k.k[1]}] = l_lidar_free_;
    }
    // Occupied columns override free columns within the same scan
    for (const auto & k : occ_keys) {
      scan_delta[Cell2D{k.k[0], k.k[1]}] = l_lidar_occ_;
    }

    for (const auto & kv : scan_delta) {
      auto it = lidar_ref_map_.find(kv.first);
      const float prev = (it != lidar_ref_map_.end()) ? it->second : 0.0f;
      const float next = std::max(l_clamp_min_, std::min(l_clamp_max_, prev + kv.second));
      lidar_ref_map_[kv.first] = next;
    }
  }

  LidarCellState queryLidarColumnState(const octomap::OcTreeKey & key) const
  {
    auto it = lidar_ref_map_.find(Cell2D{key.k[0], key.k[1]});
    if (it == lidar_ref_map_.end()) {
      return LidarCellState::Unknown;
    }
    if (it->second > l_occ_thres_) {
      return LidarCellState::Occupied;
    }
    if (it->second < l_occ_thres_) {
      return LidarCellState::Free;
    }
    return LidarCellState::Unknown;
  }

  bool hasNearbyLidarOccupied(const octomap::OcTreeKey & key, int radius_cells) const
  {
    if (radius_cells <= 0) {
      return false;
    }
    const int cx = static_cast<int>(key.k[0]);
    const int cy = static_cast<int>(key.k[1]);
    constexpr int kMaxKey = static_cast<int>(std::numeric_limits<octomap::key_type>::max());

    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      const int ny = cy + dy;
      if (ny < 0 || ny > kMaxKey) {
        continue;
      }
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int nx = cx + dx;
        if (nx < 0 || nx > kMaxKey) {
          continue;
        }
        auto it = lidar_ref_map_.find(Cell2D{
          static_cast<octomap::key_type>(nx),
          static_cast<octomap::key_type>(ny)});
        if (it != lidar_ref_map_.end() && it->second > l_occ_thres_) {
          return true;
        }
      }
    }
    return false;
  }

  // Fuse LiDAR and ultrasonic log-odds deltas using the 2D LiDAR column map as a guideline.
  void fuseLidarGuidedDeltas(
    const KeyFloatMap & lidar_delta,
    const KeyFloatMap & us_delta,
    const octomap::KeySet & us_cone_attenuated_keys,
    KeyFloatMap & combined_delta) const
  {
    combined_delta = lidar_delta;

    if (!enable_lidar_guidance_) {
      for (const auto & kv : us_delta) {
        combined_delta[kv.first] += kv.second;
      }
      return;
    }

    for (const auto & kv : us_delta) {
      const octomap::OcTreeKey & k = kv.first;
      const float us_l = kv.second;
      const LidarCellState lidar_state = queryLidarColumnState(k);

      float weight = 1.0f;
      if (us_l < 0.0f && lidar_state == LidarCellState::Occupied) {
        // Never let specular/noisy ultrasonic misses carve holes through LiDAR walls.
        weight = static_cast<float>(us_weight_free_on_lidar_occ_);
      } else if (us_l > 0.0f && lidar_state == LidarCellState::Occupied) {
        // Confirmed solid geometry in the same (x, y) column.
        weight = static_cast<float>(us_weight_occ_on_lidar_occ_);
      } else if (us_l > 0.0f && lidar_state == LidarCellState::Free) {
        // Conflict: either US cone bleed/multipath next to a LiDAR wall, or an
        // unexplained obstacle (e.g., glass or obstacle outside the 2D LiDAR plane).
        if (hasNearbyLidarOccupied(k, lidar_guide_neighbor_radius_cells_)) {
          // Avoid double-attenuating keys already scaled down by cone-bleed tightening.
          if (us_cone_attenuated_keys.find(k) == us_cone_attenuated_keys.end()) {
            weight = static_cast<float>(us_weight_occ_near_lidar_occ_);
          }
        } else {
          weight = static_cast<float>(us_weight_occ_on_lidar_free_);
        }
      }

      if (weight > 0.0f) {
        combined_delta[k] += weight * us_l;
      }
    }
  }

  // Calculate log-odds update for US sensor based on beam angle 
  float computeUltrasonicConeLogOdds(double theta_rad) const
  {
    if (us_cone_sigma_rad_ <= 1e-6) {
      return l_us_occ_;
    }
    // Gaussian falloff away from beam axis
    const double weight = std::exp(-(theta_rad * theta_rad) / (2.0 * us_cone_sigma_rad_ * us_cone_sigma_rad_));
    const double p = 0.5 + (us_p_occ_ - 0.5) * weight;
    return octomap::logodds(static_cast<float>(std::min(0.99, std::max(0.51, p))));
  }

  // Ultrasonic ISM calculation for later Bayesian processing
  void accumulateUltrasonicISM(
    const rclcpp::Time & scan_stamp,
    KeyFloatMap & us_delta,
    octomap::KeySet & us_cone_attenuated_keys)
  {
    // Snapshot synchronized ultrasonic readings within sync_slop_sec_ (zero-padding if absent)
    std::vector<sensor_msgs::msg::Range::SharedPtr> synced_msgs;
    {
      std::lock_guard<std::mutex> lock(us_mutex_);
      for (const auto & name : ultrasonic_names_) {
        auto it = latest_us_.find(name);
        if (it == latest_us_.end() || !it->second.msg || it->second.consumed) {
          continue;
        }
        const rclcpp::Time us_stamp(it->second.msg->header.stamp);
        const double dt = std::abs((scan_stamp - us_stamp).seconds()); 
        if (dt <= sync_slop_sec_) { // CHECK IF sync_slop_sec_ IS GOOD ENOUGH
          synced_msgs.push_back(it->second.msg);
          it->second.consumed = true;
        }
      }
    }

    if (synced_msgs.empty()) {
      return;  // Zero-padding: non-informative (p = 0.5 -> delta_l = 0)
    }

    // Half-angle samples matching ultrasonic FOV (0.2618 rad total -> +/- 0.1309 rad)
    static constexpr double kConeAngles[] = {0.0, -0.1309, -0.06545, 0.06545, 0.1309};

    KeyFloatMap us_occ_max;
    octomap::KeySet us_free_keys;
    octomap::KeyRay ray;

    for (const auto & msg : synced_msgs) {
      tf2::Transform tf_map_us;
      const rclcpp::Time us_stamp(msg->header.stamp);
      if (!lookupTransform(msg->header.frame_id, us_stamp, tf_map_us)) {
        continue;
      }

      const octomap::point3d origin = transformPoint(tf_map_us, 0.0, 0.0, 0.0);
      const double min_r = std::max<double>(msg->min_range, us_min_range_);
      const double max_r = std::min<double>(msg->max_range, us_max_range_);
      const double r     = static_cast<double>(msg->range);

      // lambda to add free space along a ray (exclude endpoint)
        auto add_free_along_ray = [&](const octomap::point3d & endpoint) {
          if (tree_->computeRayKeys(origin, endpoint, ray)) {
              for (const auto & k : ray) {
                  us_free_keys.insert(k);
              }
          }
        };

        // add free along a ray and collect candidate occupied endpoints for this US reading
        struct ConeHitSample
        {
          octomap::OcTreeKey key;
          float log_occ;
          bool lidar_occ;
        };
        std::vector<ConeHitSample> hit_samples;
        bool cone_anchored_to_lidar = false;

        auto record_hit_sample = [&](double lx, double ly, double lz, float log_occ) {
          const octomap::point3d pt = transformPoint(tf_map_us, lx, ly, lz);

          add_free_along_ray(pt);

          octomap::OcTreeKey k;
          if (tree_->coordToKeyChecked(pt, k)) {
            const bool is_lidar_occ =
              enable_lidar_guidance_ && (queryLidarColumnState(k) == LidarCellState::Occupied);
            if (is_lidar_occ) {
              cone_anchored_to_lidar = true;
            }
            hit_samples.push_back(ConeHitSample{k, log_occ, is_lidar_occ});
          }
        };

      // if hit is valid and within range, record hit sample
      if (std::isfinite(r) && r >= min_r && r < max_r - 1e-3) {
        // central ray
        record_hit_sample(r, 0.0, 0.0, l_us_occ_);

        // cone samples
        if (us_enable_cone_sampling_) {
          for (size_t i = 1; i < sizeof(kConeAngles) / sizeof(kConeAngles[0]); ++i)
          {
            const double a = kConeAngles[i];
            const float l_sample = computeUltrasonicConeLogOdds(a);
            const double ca = r * std::cos(a);
            const double sa = r * std::sin(a);
            record_hit_sample(ca, sa, 0.0, l_sample); // horizontal 
            record_hit_sample(ca, 0.0, sa, l_sample); // vertical 
          }
        }

        // If any ray in this cone lands on a LiDAR-confirmed column, down-weight the
        // remaining non-LiDAR-occupied cone samples to tighten wall edges against cone bleed.
        for (const auto & s : hit_samples) {
          const bool attenuated = cone_anchored_to_lidar && !s.lidar_occ;
          const float scale = attenuated ? static_cast<float>(us_cone_bleed_weight_) : 1.0f;
          const float weighted_log_occ = s.log_occ * scale;
          if (weighted_log_occ <= 0.0f) {
            continue;
          }
          auto it = us_occ_max.find(s.key);
          if (it == us_occ_max.end() || weighted_log_occ > it->second) {
            us_occ_max[s.key] = weighted_log_occ;
            if (attenuated) {
              us_cone_attenuated_keys.insert(s.key);
            } else {
              us_cone_attenuated_keys.erase(s.key);
            }
          }
        }
      }
      // if hit is invalid or beyond max range, add free key along ray to (excluded) endpoint
      else if ((std::isinf(r) && r > 0.0) || (std::isfinite(r) && r >= max_r - 1e-3)){
        // central ray
        const octomap::point3d far_pt = transformPoint(tf_map_us, max_r, 0.0, 0.0);
        add_free_along_ray(far_pt);

        // cone samples
        if (us_enable_cone_sampling_) {
          for (size_t i = 1; i < sizeof(kConeAngles) / sizeof(kConeAngles[0]); ++i) {
            const double a = kConeAngles[i];
            const double ca = max_r * std::cos(a);
            const double sa = max_r * std::sin(a);

            const octomap::point3d horizontal_pt = transformPoint(tf_map_us, ca, sa, 0.0);
            add_free_along_ray(horizontal_pt); // horizontal

            const octomap::point3d vertical_pt = transformPoint(tf_map_us, ca, 0.0, sa);
            add_free_along_ray(vertical_pt); // vertical
          }
        }
      }
    }

    // occupied keys take precedence over free keys
    for (const auto & k : us_free_keys) {
      if (us_occ_max.find(k) == us_occ_max.end()) {
        us_delta[k] = l_us_free_;
      }
    }
    for (const auto & kv : us_occ_max) {
      us_delta[kv.first] = kv.second;
    }
  }

  // lidar callback
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {

    // check for lidar -> map tf
    const rclcpp::Time scan_stamp(scan->header.stamp);
    tf2::Transform tf_map_laser;
    if (!lookupTransform(scan->header.frame_id, scan_stamp, tf_map_laser)) {
      return;
    }

    KeyFloatMap lidar_delta;
    KeyFloatMap us_delta;
    octomap::KeySet lidar_occ_keys;
    octomap::KeySet lidar_free_keys;
    octomap::KeySet us_cone_attenuated_keys;
    accumulateLidarISM(scan, tf_map_laser, lidar_delta, lidar_occ_keys, lidar_free_keys);
    updateLidarReferenceMap(lidar_occ_keys, lidar_free_keys);
    accumulateUltrasonicISM(scan_stamp, us_delta, us_cone_attenuated_keys);

    // Combine per-sensor log-odds updates with LiDAR-guided weighting
    KeyFloatMap combined_delta;
    fuseLidarGuidedDeltas(lidar_delta, us_delta, us_cone_attenuated_keys, combined_delta);

    if (combined_delta.empty()) {
      return;
    }

    {
      // calculate leaf nodes, then inner nodes and prune every N updates
      std::lock_guard<std::mutex> lock(tree_mutex_);
      for (const auto & kv : combined_delta) {
        tree_->updateNode(kv.first, kv.second, /*lazy_eval=*/true);
      }

      tree_->updateInnerOccupancy();
      if (++update_count_ % std::max(1, prune_every_n_updates_) == 0) {
        tree_->prune();
      }
    }
  }

  void publishMapOutputs()
  {
    const rclcpp::Time now      = get_clock()->now();
    const bool pub_occ_markers  = occupied_markers_pub_->get_subscription_count() > 0;
    const bool pub_free_markers = free_markers_pub_->get_subscription_count() > 0 && false; // disabled for now
    const bool pub_centers      = centers_cloud_pub_->get_subscription_count() > 0 && false; // disabled for now
    const bool pub_proj_2d      = projected_map_pub_->get_subscription_count() > 0 && false; // disabled for now

    if (!pub_occ_markers && !pub_free_markers && !pub_centers && !pub_proj_2d) {
      return;
    }

    std::lock_guard<std::mutex> lock(tree_mutex_);
    if (tree_->size() == 0) {
      return;
    }

    const unsigned int max_depth = tree_->getTreeDepth();
    std::vector<visualization_msgs::msg::Marker> occ_markers(max_depth + 1);
    std::vector<visualization_msgs::msg::Marker> free_markers(max_depth + 1);

    std::vector<octomap::point3d> center_points;
    if (pub_centers) {
      center_points.reserve(tree_->getNumLeafNodes() / 2);
    }

    // Bounds for 2D projection
    bool has_proj_cells = false;
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    struct ProjLeaf
    {
      double x;
      double y;
      double size;
      bool occupied;
    };
    std::vector<ProjLeaf> proj_leaves;

    for (auto it = tree_->begin_leafs(), end = tree_->end_leafs(); it != end; ++it) {
      const unsigned int depth = it.getDepth();
      const double x = it.getX();
      const double y = it.getY();
      const double z = it.getZ();
      const double size = it.getSize();
      const bool is_occ = tree_->isNodeOccupied(*it);

      // publish occupied voxels
      if (is_occ) {
        if (pub_occ_markers) {
          geometry_msgs::msg::Point pt;
          pt.x = x;
          pt.y = y;
          pt.z = z;
          occ_markers[depth].points.push_back(pt);
          occ_markers[depth].colors.push_back(
            heightToColor(z, color_min_z_, color_max_z_, 1.0f));
        }
        // publish center points
        if (pub_centers) {
          center_points.emplace_back(
            static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        }
      } 

      // publish free voxels
      else if (pub_free_markers) {
        geometry_msgs::msg::Point pt;
        pt.x = x;
        pt.y = y;
        pt.z = z;
        free_markers[depth].points.push_back(pt);
      }

      // 2d occupancy grid projection
      if (pub_proj_2d && z >= projected_min_z_ && z <= projected_max_z_) {
        const double half = size * 0.5;
        if (!has_proj_cells) {
          min_x = x - half;
          max_x = x + half;
          min_y = y - half;
          max_y = y + half;
          has_proj_cells = true;
        } else {
          min_x = std::min(min_x, x - half);
          max_x = std::max(max_x, x + half);
          min_y = std::min(min_y, y - half);
          max_y = std::max(max_y, y + half);
        }
        proj_leaves.push_back(ProjLeaf{x, y, size, is_occ});
      }
    }

    // lambda MarkerArray builder for rviz
    auto build_marker_array = [&](std::vector<visualization_msgs::msg::Marker> & markers, const std::string & ns, 
      bool use_per_point_color, float r, float g, float b, float a)
    {
      visualization_msgs::msg::MarkerArray array;
      array.markers.reserve(max_depth + 1);
      for (unsigned int d = 0; d <= max_depth; ++d) {
        auto & m = markers[d];
        m.header.frame_id = map_frame_;
        m.header.stamp = now;
        m.ns = ns;
        m.id = static_cast<int>(d);
        m.type = visualization_msgs::msg::Marker::CUBE_LIST;
        const double voxel_size = tree_->getNodeSize(d);
        m.scale.x = voxel_size;
        m.scale.y = voxel_size;
        m.scale.z = voxel_size;
        if (m.points.empty()) {
          m.action = visualization_msgs::msg::Marker::DELETE;
        } else {
          m.action = visualization_msgs::msg::Marker::ADD;
          if (!use_per_point_color) {
            m.color.r = r;
            m.color.g = g;
            m.color.b = b;
            m.color.a = a;
          }
        }
        array.markers.push_back(std::move(m));
      }
      return array;
    };

    if (pub_occ_markers) {
      occupied_markers_pub_->publish(
        build_marker_array(occ_markers, "occupied_voxels", true, 1.0f, 1.0f, 1.0f, 1.0f));
    }

    if (pub_free_markers) {
      free_markers_pub_->publish(
        build_marker_array(free_markers, "free_voxels", false, 0.2f, 0.8f, 0.2f, 0.15f));
    }

    if (pub_centers) {
      sensor_msgs::msg::PointCloud2 cloud;
      cloud.header.frame_id = map_frame_;
      cloud.header.stamp = now;
      cloud.height = 1;
      cloud.width = static_cast<uint32_t>(center_points.size());
      cloud.is_dense = true;

      sensor_msgs::PointCloud2Modifier modifier(cloud);
      modifier.setPointCloud2FieldsByString(1, "xyz");
      modifier.resize(center_points.size());

      sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
      sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
      sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
      for (const auto & p : center_points) {
        *ix = p.x();
        *iy = p.y();
        *iz = p.z();
        ++ix;
        ++iy;
        ++iz;
      }
      centers_cloud_pub_->publish(cloud);
    }

    if (pub_proj_2d && has_proj_cells) {
      nav_msgs::msg::OccupancyGrid grid;
      grid.header.frame_id = map_frame_;
      grid.header.stamp = now;
      grid.info.resolution = static_cast<float>(resolution_);
      grid.info.origin.position.x = min_x;
      grid.info.origin.position.y = min_y;
      grid.info.origin.position.z = 0.0;
      grid.info.origin.orientation.w = 1.0;

      const uint32_t width = static_cast<uint32_t>(
        std::max(1.0, std::ceil((max_x - min_x) / resolution_)));
      const uint32_t height = static_cast<uint32_t>(
        std::max(1.0, std::ceil((max_y - min_y) / resolution_)));
      grid.info.width = width;
      grid.info.height = height;
      grid.data.assign(static_cast<size_t>(width) * height, -1);

      for (const auto & leaf : proj_leaves) {
        const double half = leaf.size * 0.5;
        const int x0 = std::max(0, static_cast<int>(std::floor((leaf.x - half - min_x) / resolution_)));
        const int y0 = std::max(0, static_cast<int>(std::floor((leaf.y - half - min_y) / resolution_)));
        const int x1 = std::min(
          static_cast<int>(width) - 1,
          static_cast<int>(std::floor((leaf.x + half - min_x - 1e-6) / resolution_)));
        const int y1 = std::min(
          static_cast<int>(height) - 1,
          static_cast<int>(std::floor((leaf.y + half - min_y - 1e-6) / resolution_)));

        for (int gy = y0; gy <= y1; ++gy) {
          for (int gx = x0; gx <= x1; ++gx) {
            const size_t idx = static_cast<size_t>(gy) * width + static_cast<size_t>(gx);
            if (leaf.occupied) {
              grid.data[idx] = 100;
            } else if (grid.data[idx] == -1) {
              grid.data[idx] = 0;
            }
          }
        }
      }

      projected_map_pub_->publish(grid);
    }
  }

  // Parameters
  std::string map_frame_;
  std::string scan_topic_;
  std::vector<std::string> ultrasonic_names_;

  double resolution_{0.05};
  double sync_slop_sec_{0.15};
  double tf_timeout_sec_{0.05};

  double lidar_p_occ_{0.70};
  double lidar_p_free_{0.40};
  double lidar_min_range_{0.06};
  double lidar_max_range_{10.0};
  double lidar_free_max_range_{8.0};

  double us_p_occ_{0.70};
  double us_p_free_{0.40};
  double us_min_range_{0.02};
  double us_max_range_{1.0};
  bool us_enable_cone_sampling_{true};
  double us_cone_sigma_rad_{0.12};

  bool enable_lidar_guidance_{true};
  int lidar_guide_neighbor_radius_cells_{2};
  double us_weight_free_on_lidar_occ_{0.0};
  double us_weight_occ_on_lidar_occ_{1.0};
  double us_weight_occ_near_lidar_occ_{0.15};
  double us_weight_occ_on_lidar_free_{0.50};
  double us_cone_bleed_weight_{0.15};

  double publish_rate_hz_{2.0};
  int prune_every_n_updates_{10};
  double color_min_z_{0.0};
  double color_max_z_{1.0};
  double projected_min_z_{0.04};
  double projected_max_z_{1.20};

  float l_lidar_occ_{0.0f};
  float l_lidar_free_{0.0f};
  float l_us_occ_{0.0f};
  float l_us_free_{0.0f};
  float l_clamp_min_{0.0f};
  float l_clamp_max_{0.0f};
  float l_occ_thres_{0.0f};

  // Persistent 2D (x, y) LiDAR guideline map (accessed only from scan_cb_group_)
  Cell2DFloatMap lidar_ref_map_;

  // OctoMap state
  std::mutex tree_mutex_;
  std::unique_ptr<octomap::OcTree> tree_;
  int update_count_{0};

  // Synchronized ultrasonic buffer
  std::mutex us_mutex_;
  std::unordered_map<std::string, UltrasonicSample> latest_us_;

  // ROS 2 interfaces
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::CallbackGroup::SharedPtr scan_cb_group_;
  rclcpp::CallbackGroup::SharedPtr us_cb_group_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> us_subs_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr occupied_markers_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr free_markers_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr centers_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr projected_map_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BayesianOctomapFusionNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
