#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>

class Pcd2Grid final : public rclcpp::Node {
public:
  Pcd2Grid() : Node("pcd2grid") {
    file_path_ = declare_parameter<std::string>("file_path", "map.pcd");
    save_path_ = declare_parameter<std::string>("map_save_path", "map");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    leaf_size_ = declare_parameter<double>("filter_leaf_size_m", 0.05);
    point_min_z_ = declare_parameter<double>("pointcloud_min_z", -100.0);
    point_max_z_ = declare_parameter<double>("pointcloud_max_z", 100.0);
    occupancy_min_z_ = declare_parameter<double>("occupancy_min_z", 0.4);
    occupancy_max_z_ = declare_parameter<double>("occupancy_max_z", 2.0);
    ground_relative_ = declare_parameter<bool>("occupancy_2d_ground_relative", true);
    resolution_ = declare_parameter<double>("resolution", 0.1);
    compress_map_ = declare_parameter<bool>("compress_map", true);
    unknown_as_free_ = declare_parameter<bool>("unknown_as_free", false);
    latch_ = declare_parameter<bool>("latch", true);
    auto_save_ = declare_parameter<bool>("auto_save", true);
    auto_exit_ = declare_parameter<bool>("auto_exit", true);

    auto qos = rclcpp::QoS(1).reliable();
    if (latch_) qos.transient_local();
    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);

    // A one-shot timer lets discovery finish before the latched map is published.
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      timer_->cancel();
      convert();
    });
  }

private:
  void convert() {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile(file_path_, *raw) < 0 || raw->empty()) {
      RCLCPP_ERROR(get_logger(), "Cannot load non-empty PCD: %s", file_path_.c_str());
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(raw);
    voxel.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
    voxel.filter(*filtered);

    std::vector<pcl::PointXYZ> points;
    points.reserve(filtered->size());
    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    for (const auto &p : *filtered) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          p.z < point_min_z_ || p.z > point_max_z_) continue;
      points.push_back(p);
      min_x = std::min(min_x, static_cast<double>(p.x));
      min_y = std::min(min_y, static_cast<double>(p.y));
      max_x = std::max(max_x, static_cast<double>(p.x));
      max_y = std::max(max_y, static_cast<double>(p.y));
    }
    if (points.empty()) {
      RCLCPP_ERROR(get_logger(), "No points remain after filtering");
      return;
    }

    // Align bounds to the grid just as an octree projection does.
    min_x = std::floor(min_x / resolution_) * resolution_;
    min_y = std::floor(min_y / resolution_) * resolution_;
    max_x = std::ceil(max_x / resolution_) * resolution_;
    max_y = std::ceil(max_y / resolution_) * resolution_;
    const auto width = static_cast<std::uint32_t>(std::floor((max_x - min_x) / resolution_)) + 1;
    const auto height = static_cast<std::uint32_t>(std::floor((max_y - min_y) / resolution_)) + 1;
    const std::size_t cell_count = static_cast<std::size_t>(width) * height;
    std::vector<double> ground(cell_count, std::numeric_limits<double>::max());

    auto index_of = [&](const pcl::PointXYZ &p) {
      const auto x = static_cast<std::uint32_t>(std::floor((p.x - min_x) / resolution_));
      const auto y = static_cast<std::uint32_t>(std::floor((p.y - min_y) / resolution_));
      return static_cast<std::size_t>(y) * width + x;
    };
    const double half_voxel = leaf_size_ * 0.5;
    for (const auto &p : points) {
      const auto index = index_of(p);
      ground[index] = std::min(ground[index], static_cast<double>(p.z) - half_voxel);
    }

    nav_msgs::msg::OccupancyGrid map;
    map.header.stamp = now();
    map.header.frame_id = frame_id_;
    map.info.resolution = resolution_;
    map.info.width = width;
    map.info.height = height;
    map.info.origin.position.x = min_x;
    map.info.origin.position.y = min_y;
    map.info.origin.orientation.w = 1.0;
    map.data.assign(cell_count, unknown_as_free_ ? 0 : -1);

    for (const auto &p : points) {
      const auto index = index_of(p);
      const double reference_z = ground_relative_ ? ground[index] : 0.0;
      const double bottom = static_cast<double>(p.z) - half_voxel;
      const double top = static_cast<double>(p.z) + half_voxel;
      if (top > reference_z + occupancy_min_z_ &&
          bottom < reference_z + occupancy_max_z_) {
        map.data[index] = 100;
      }
    }

    // compress_map was true in the old launch. OccupancyGrid is already the
    // compressed 2-D result here; no full 3-D octree is retained or published.
    (void)compress_map_;
    publisher_->publish(map);
    RCLCPP_INFO(get_logger(), "Published /map: %ux%u at %.3f m from %zu/%zu points",
                width, height, resolution_, points.size(), raw->size());
    if (auto_save_) save(map);
    if (auto_exit_) rclcpp::shutdown();
  }

  void save(const nav_msgs::msg::OccupancyGrid &map) {
    const std::filesystem::path base(save_path_);
    if (base.has_parent_path()) std::filesystem::create_directories(base.parent_path());
    const std::string pgm_path = save_path_ + ".pgm";
    const std::string yaml_path = save_path_ + ".yaml";

    std::ofstream pgm(pgm_path, std::ios::binary);
    pgm << "P5\n# CREATOR: pcd2grid " << map.info.resolution << " m/pix\n"
        << map.info.width << " " << map.info.height << "\n255\n";
    for (int y = static_cast<int>(map.info.height) - 1; y >= 0; --y) {
      for (std::uint32_t x = 0; x < map.info.width; ++x) {
        const auto value = map.data[static_cast<std::size_t>(y) * map.info.width + x];
        const unsigned char pixel = value < 0 ? (unknown_as_free_ ? 254 : 205) : (value >= 65 ? 0 : 254);
        pgm.write(reinterpret_cast<const char *>(&pixel), 1);
      }
    }
    pgm.close();

    std::ofstream yaml(yaml_path);
    yaml << "image: " << base.filename().string() << ".pgm\n"
         << "mode: trinary\n"
         << "resolution: " << map.info.resolution << "\n"
         << "origin: [" << map.info.origin.position.x << ", "
         << map.info.origin.position.y << ", 0.0]\n"
         << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
    RCLCPP_INFO(get_logger(), "Saved %s and %s", pgm_path.c_str(), yaml_path.c_str());
  }

  std::string file_path_, save_path_, frame_id_;
  double leaf_size_, point_min_z_, point_max_z_;
  double occupancy_min_z_, occupancy_max_z_, resolution_;
  bool ground_relative_, compress_map_, latch_, auto_save_, auto_exit_;
  bool unknown_as_free_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Pcd2Grid>());
  rclcpp::shutdown();
  return 0;
}
