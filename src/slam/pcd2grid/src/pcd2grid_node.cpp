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
    remove_ground_ = declare_parameter<bool>("remove_ground", true);
    ground_grid_resolution_ = declare_parameter<double>("ground_grid_resolution", 0.4);
    ground_height_threshold_ = declare_parameter<double>("ground_height_threshold", 0.25);
    ground_height_quantile_ = declare_parameter<double>("ground_height_quantile", 0.2);
    ground_neighbor_radius_ = declare_parameter<int>("ground_neighbor_radius", 1);
    ground_min_points_per_cell_ = declare_parameter<int>("ground_min_points_per_cell", 3);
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

    double voxel_origin_x = 0.0;
    double voxel_origin_y = 0.0;
    double voxel_origin_z = 0.0;
    for (const auto &p : *raw) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        voxel_origin_x = p.x;
        voxel_origin_y = p.y;
        voxel_origin_z = p.z;
        break;
      }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr voxel_input(new pcl::PointCloud<pcl::PointXYZ>);
    voxel_input->reserve(raw->size());
    double shifted_min_x = std::numeric_limits<double>::max();
    double shifted_min_y = std::numeric_limits<double>::max();
    double shifted_min_z = std::numeric_limits<double>::max();
    double shifted_max_x = std::numeric_limits<double>::lowest();
    double shifted_max_y = std::numeric_limits<double>::lowest();
    double shifted_max_z = std::numeric_limits<double>::lowest();
    for (const auto &p : *raw) {
      pcl::PointXYZ shifted;
      shifted.x = p.x - voxel_origin_x;
      shifted.y = p.y - voxel_origin_y;
      shifted.z = p.z - voxel_origin_z;
      voxel_input->push_back(shifted);
      if (!std::isfinite(shifted.x) || !std::isfinite(shifted.y) || !std::isfinite(shifted.z)) continue;
      shifted_min_x = std::min(shifted_min_x, static_cast<double>(shifted.x));
      shifted_min_y = std::min(shifted_min_y, static_cast<double>(shifted.y));
      shifted_min_z = std::min(shifted_min_z, static_cast<double>(shifted.z));
      shifted_max_x = std::max(shifted_max_x, static_cast<double>(shifted.x));
      shifted_max_y = std::max(shifted_max_y, static_cast<double>(shifted.y));
      shifted_max_z = std::max(shifted_max_z, static_cast<double>(shifted.z));
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    const auto voxel_bins = [this](double min_v, double max_v) {
      return std::floor((max_v - min_v) / leaf_size_) + 1.0;
    };
    const double estimated_voxels = leaf_size_ > 0.0
      ? voxel_bins(shifted_min_x, shifted_max_x) *
          voxel_bins(shifted_min_y, shifted_max_y) *
          voxel_bins(shifted_min_z, shifted_max_z)
      : std::numeric_limits<double>::infinity();
    if (leaf_size_ <= 0.0 || estimated_voxels > static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
      *filtered = *voxel_input;
      RCLCPP_WARN(get_logger(),
                  "Skipping 3-D voxel filter because %.0f estimated voxels would exceed PCL limits",
                  estimated_voxels);
    } else {
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(voxel_input);
      voxel.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
      voxel.filter(*filtered);
    }

    std::vector<pcl::PointXYZ> points;
    points.reserve(filtered->size());
    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    for (const auto &p : *filtered) {
      pcl::PointXYZ point;
      point.x = p.x + voxel_origin_x;
      point.y = p.y + voxel_origin_y;
      point.z = p.z + voxel_origin_z;
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
          point.z < point_min_z_ || point.z > point_max_z_) continue;
      points.push_back(point);
      min_x = std::min(min_x, static_cast<double>(point.x));
      min_y = std::min(min_y, static_cast<double>(point.y));
      max_x = std::max(max_x, static_cast<double>(point.x));
      max_y = std::max(max_y, static_cast<double>(point.y));
    }
    if (points.empty()) {
      RCLCPP_ERROR(get_logger(), "No points remain after filtering");
      return;
    }

    const auto obstacle_points = remove_ground_ ? removeGround(points) : points;
    if (obstacle_points.empty()) {
      RCLCPP_WARN(get_logger(),
                  "All %zu filtered points were classified as ground; saving an empty traversable map",
                  points.size());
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

    for (const auto &p : obstacle_points) {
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
    RCLCPP_INFO(get_logger(),
                "Published /map: %ux%u at %.3f m from %zu obstacle points, %zu filtered points, %zu raw points",
                width, height, resolution_, obstacle_points.size(), points.size(), raw->size());
    if (auto_save_) save(map);
    if (auto_exit_) rclcpp::shutdown();
  }

  std::vector<pcl::PointXYZ> removeGround(const std::vector<pcl::PointXYZ> &points) const {
    if (ground_grid_resolution_ <= 0.0 || ground_height_threshold_ <= 0.0) {
      RCLCPP_WARN(get_logger(),
                  "Invalid ground filter parameters; keeping all points for occupancy projection");
      return points;
    }

    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    for (const auto &p : points) {
      min_x = std::min(min_x, static_cast<double>(p.x));
      min_y = std::min(min_y, static_cast<double>(p.y));
      max_x = std::max(max_x, static_cast<double>(p.x));
      max_y = std::max(max_y, static_cast<double>(p.y));
    }

    const auto width = static_cast<std::uint32_t>(std::floor((max_x - min_x) / ground_grid_resolution_)) + 1;
    const auto height = static_cast<std::uint32_t>(std::floor((max_y - min_y) / ground_grid_resolution_)) + 1;
    const std::size_t cell_count = static_cast<std::size_t>(width) * height;
    std::vector<std::vector<double>> z_samples(cell_count);

    auto coarse_index = [&](const pcl::PointXYZ &p) {
      const auto x = static_cast<std::uint32_t>(std::floor((p.x - min_x) / ground_grid_resolution_));
      const auto y = static_cast<std::uint32_t>(std::floor((p.y - min_y) / ground_grid_resolution_));
      return static_cast<std::size_t>(y) * width + x;
    };

    for (const auto &p : points) {
      z_samples[coarse_index(p)].push_back(static_cast<double>(p.z));
    }

    const int neighbor_radius = std::max(0, ground_neighbor_radius_);
    const int min_points = std::max(1, ground_min_points_per_cell_);
    const double quantile = std::clamp(ground_height_quantile_, 0.0, 1.0);
    std::vector<double> ground_z(cell_count, std::numeric_limits<double>::max());
    for (std::size_t i = 0; i < z_samples.size(); ++i) {
      auto &cell = z_samples[i];
      if (static_cast<int>(cell.size()) < min_points) continue;
      const auto nth = static_cast<std::size_t>(std::floor((cell.size() - 1) * quantile));
      std::nth_element(cell.begin(), cell.begin() + nth, cell.end());
      ground_z[i] = cell[nth];
    }

    std::vector<pcl::PointXYZ> obstacles;
    obstacles.reserve(points.size());
    std::size_t ground_count = 0;

    for (const auto &p : points) {
      const int cx = static_cast<int>(std::floor((p.x - min_x) / ground_grid_resolution_));
      const int cy = static_cast<int>(std::floor((p.y - min_y) / ground_grid_resolution_));
      double local_ground_z = std::numeric_limits<double>::max();

      for (int dy = -neighbor_radius; dy <= neighbor_radius; ++dy) {
        const int y = cy + dy;
        if (y < 0 || y >= static_cast<int>(height)) continue;
        for (int dx = -neighbor_radius; dx <= neighbor_radius; ++dx) {
          const int x = cx + dx;
          if (x < 0 || x >= static_cast<int>(width)) continue;
          const auto index = static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x);
          if (ground_z[index] != std::numeric_limits<double>::max()) {
            local_ground_z = std::min(local_ground_z, ground_z[index]);
          }
        }
      }

      if (local_ground_z == std::numeric_limits<double>::max()) {
        obstacles.push_back(p);
        continue;
      }

      if (static_cast<double>(p.z) <= local_ground_z + ground_height_threshold_) {
        ++ground_count;
      } else {
        obstacles.push_back(p);
      }
    }

    RCLCPP_INFO(get_logger(),
                "Ground filter removed %zu/%zu points using %.2f m cells, %.2f m height threshold, %.2f quantile",
                ground_count, points.size(), ground_grid_resolution_, ground_height_threshold_, quantile);
    return obstacles;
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
  double ground_grid_resolution_, ground_height_threshold_, ground_height_quantile_;
  int ground_neighbor_radius_, ground_min_points_per_cell_;
  bool ground_relative_, remove_ground_, compress_map_, latch_, auto_save_, auto_exit_;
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
