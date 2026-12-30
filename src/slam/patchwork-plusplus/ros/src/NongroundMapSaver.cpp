#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace {

struct VoxelKey {
  std::int64_t x;
  std::int64_t y;
  std::int64_t z;

  bool operator==(const VoxelKey &other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey &key) const {
    std::size_t seed = std::hash<std::int64_t>{}(key.x);
    seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<std::int64_t>{}(key.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

struct VoxelAccumulator {
  double x_sum{0.0};
  double y_sum{0.0};
  double z_sum{0.0};
  std::uint32_t count{0};
};

}  // namespace

class NongroundMapSaver final : public rclcpp::Node {
public:
  NongroundMapSaver() : Node("nonground_map_saver") {
    output_path_ = declare_parameter<std::string>("output_path", "map_nonground.pcd");
    voxel_size_ = declare_parameter<double>("voxel_size", 0.15);
    min_range_ = declare_parameter<double>("min_range", 1.0);
    max_range_ = declare_parameter<double>("max_range", 50.0);
    keyframe_translation_ = declare_parameter<double>("keyframe_translation", 0.5);
    keyframe_rotation_rad_ =
        declare_parameter<double>("keyframe_rotation_deg", 5.0) * M_PI / 180.0;
    sync_tolerance_ = declare_parameter<double>("sync_tolerance", 0.03);

    if (voxel_size_ <= 0.0 || min_range_ < 0.0 || max_range_ <= min_range_ ||
        keyframe_translation_ < 0.0 || keyframe_rotation_rad_ < 0.0 ||
        sync_tolerance_ < 0.0) {
      throw std::invalid_argument("Invalid nonground map saver parameters");
    }

    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", rclcpp::QoS(100).best_effort(),
        std::bind(&NongroundMapSaver::odomCallback, this, std::placeholders::_1));
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/patchworkpp/nonground", rclcpp::SensorDataQoS().keep_last(10),
        std::bind(&NongroundMapSaver::cloudCallback, this, std::placeholders::_1));

    save_service_ = create_service<std_srvs::srv::Trigger>(
        "/nonground_map_save",
        std::bind(&NongroundMapSaver::saveCallback, this, std::placeholders::_1,
                  std::placeholders::_2));

    RCLCPP_INFO(
        get_logger(),
        "Nonground map: %s (voxel %.2f m, keyframe %.2f m / %.1f deg)",
        output_path_.c_str(), voxel_size_, keyframe_translation_,
        keyframe_rotation_rad_ * 180.0 / M_PI);
  }

private:
  bool isKeyframe(const Eigen::Vector3d &position,
                  const Eigen::Quaterniond &orientation) const {
    if (!have_keyframe_) return true;
    return (position - last_position_).norm() >= keyframe_translation_ ||
           last_orientation_.angularDistance(orientation) >= keyframe_rotation_rad_;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr odom_msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_cache_.push_back(odom_msg);
    while (odom_cache_.size() > 200) odom_cache_.pop_front();
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto cloud_stamp = rclcpp::Time(cloud_msg->header.stamp).nanoseconds();
    nav_msgs::msg::Odometry::ConstSharedPtr odom_msg;
    auto best_difference = std::numeric_limits<std::int64_t>::max();
    for (auto iterator = odom_cache_.rbegin(); iterator != odom_cache_.rend(); ++iterator) {
      const auto odom_stamp = rclcpp::Time((*iterator)->header.stamp).nanoseconds();
      const auto difference = std::llabs(cloud_stamp - odom_stamp);
      if (difference < best_difference) {
        best_difference = difference;
        odom_msg = *iterator;
      }
      if (odom_stamp < cloud_stamp && difference > best_difference) break;
    }
    const auto tolerance_ns =
        static_cast<std::int64_t>(sync_tolerance_ * 1000000000.0);
    if (!odom_msg || best_difference > tolerance_ns) {
      ++unmatched_clouds_;
      if (unmatched_clouds_ == 1 || unmatched_clouds_ % 100 == 0) {
        RCLCPP_WARN(get_logger(),
                    "No FAST-LIO pose within %.0f ms for nonground cloud (%zu unmatched)",
                    sync_tolerance_ * 1000.0, unmatched_clouds_);
      }
      return;
    }

    const auto &pose = odom_msg->pose.pose;
    Eigen::Quaterniond world_from_body_rotation(
        pose.orientation.w, pose.orientation.x, pose.orientation.y,
        pose.orientation.z);
    if (world_from_body_rotation.norm() < 1e-9) return;
    world_from_body_rotation.normalize();
    const Eigen::Vector3d world_from_body_translation(
        pose.position.x, pose.position.y, pose.position.z);

    if (!isKeyframe(world_from_body_translation, world_from_body_rotation)) return;

    pcl::PointCloud<pcl::PointXYZ> lidar_cloud;
    pcl::fromROSMsg(*cloud_msg, lidar_cloud);
    const double min_range_squared = min_range_ * min_range_;
    const double max_range_squared = max_range_ * max_range_;

    for (const auto &point : lidar_cloud) {
      if (!pcl::isFinite(point)) continue;
      const Eigen::Vector3d lidar_point(point.x, point.y, point.z);
      const double range_squared = lidar_point.squaredNorm();
      if (range_squared < min_range_squared || range_squared > max_range_squared) continue;

      const Eigen::Vector3d world_point =
          world_from_body_rotation * lidar_point + world_from_body_translation;
      const VoxelKey key{
          static_cast<std::int64_t>(std::floor(world_point.x() / voxel_size_)),
          static_cast<std::int64_t>(std::floor(world_point.y() / voxel_size_)),
          static_cast<std::int64_t>(std::floor(world_point.z() / voxel_size_))};
      auto &voxel = voxels_[key];
      voxel.x_sum += world_point.x();
      voxel.y_sum += world_point.y();
      voxel.z_sum += world_point.z();
      if (voxel.count < std::numeric_limits<std::uint32_t>::max()) ++voxel.count;
    }

    have_keyframe_ = true;
    last_position_ = world_from_body_translation;
    last_orientation_ = world_from_body_rotation;
    ++keyframes_;
    if (keyframes_ == 1 || keyframes_ % 50 == 0) {
      RCLCPP_INFO(get_logger(), "Nonground keyframes: %zu, voxels: %zu",
                  keyframes_, voxels_.size());
    }
  }

  void saveCallback(const std_srvs::srv::Trigger::Request::ConstSharedPtr,
                    std_srvs::srv::Trigger::Response::SharedPtr response) {
    pcl::PointCloud<pcl::PointXYZ> output;
    std::size_t keyframes = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (voxels_.empty()) {
        response->success = false;
        response->message = "No synchronized nonground keyframes received.";
        return;
      }
      output.reserve(voxels_.size());
      for (const auto &[key, voxel] : voxels_) {
        (void)key;
        const double divisor = static_cast<double>(voxel.count);
        output.emplace_back(static_cast<float>(voxel.x_sum / divisor),
                            static_cast<float>(voxel.y_sum / divisor),
                            static_cast<float>(voxel.z_sum / divisor));
      }
      keyframes = keyframes_;
    }

    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = true;
    try {
      const std::filesystem::path path(output_path_);
      if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
      if (pcl::io::savePCDFileBinary(output_path_, output) != 0) {
        throw std::runtime_error("PCL writer returned an error");
      }
    } catch (const std::exception &error) {
      response->success = false;
      response->message = std::string("Failed to save nonground map: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
      return;
    }

    response->success = true;
    response->message = "Saved " + std::to_string(output.size()) + " points from " +
                        std::to_string(keyframes) + " keyframes to " + output_path_;
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  std::string output_path_;
  double voxel_size_{0.15};
  double min_range_{1.0};
  double max_range_{50.0};
  double keyframe_translation_{0.5};
  double keyframe_rotation_rad_{5.0 * M_PI / 180.0};
  double sync_tolerance_{0.03};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;

  std::mutex mutex_;
  std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> odom_cache_;
  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> voxels_;
  bool have_keyframe_{false};
  Eigen::Vector3d last_position_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond last_orientation_{Eigen::Quaterniond::Identity()};
  std::size_t keyframes_{0};
  std::size_t unmatched_clouds_{0};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NongroundMapSaver>());
  rclcpp::shutdown();
  return 0;
}
