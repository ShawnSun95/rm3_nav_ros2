#include <algorithm>
#include <cmath>
#include <cstdio>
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
    pgm_z_min_ = declare_parameter<double>("pgm_z_min", -1.0);
    pgm_z_max_ = declare_parameter<double>("pgm_z_max", 1.0);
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
    save_z_map_ = declare_parameter<bool>("save_z_map", true);
    z_color_min_ = declare_parameter<double>("z_color_min", -1.0);
    z_color_max_ = declare_parameter<double>("z_color_max", 1.0);
    z_color_min_quantile_ = declare_parameter<double>("z_color_min_quantile", 0.02);
    z_color_max_quantile_ = declare_parameter<double>("z_color_max_quantile", 0.98);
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

    std::size_t pgm_z_range_cells = 0;
    const double pgm_z_min = std::min(pgm_z_min_, pgm_z_max_);
    const double pgm_z_max = std::max(pgm_z_min_, pgm_z_max_);
    for (const auto &p : points) {
      if (static_cast<double>(p.z) < pgm_z_min || static_cast<double>(p.z) > pgm_z_max) continue;
      const auto index = index_of(p);
      if (map.data[index] != 100) ++pgm_z_range_cells;
      map.data[index] = 100;
    }

    // compress_map was true in the old launch. OccupancyGrid is already the
    // compressed 2-D result here; no full 3-D octree is retained or published.
    (void)compress_map_;
    publisher_->publish(map);
    RCLCPP_INFO(get_logger(),
                "Published /map: %ux%u at %.3f m from %zu obstacle points, %zu filtered points, %zu raw points",
                width, height, resolution_, obstacle_points.size(), points.size(), raw->size());
    RCLCPP_INFO(get_logger(),
                "Marked %zu additional /map cells from absolute z range [%.3f, %.3f] m",
                pgm_z_range_cells, pgm_z_min, pgm_z_max);
    if (auto_save_) save(map, ground);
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

  void save(const nav_msgs::msg::OccupancyGrid &map, const std::vector<double> &ground) {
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

    if (save_z_map_) saveZMap(map, ground);
  }

  void saveZMap(const nav_msgs::msg::OccupancyGrid &map, const std::vector<double> &ground) const {
    if (ground.size() != map.data.size()) {
      RCLCPP_WARN(get_logger(),
                  "Skipping z map image save because z cells (%zu) do not match occupancy cells (%zu)",
                  ground.size(), map.data.size());
      return;
    }

    std::vector<double> finite_z;
    finite_z.reserve(ground.size());
    for (const auto z : ground) {
      if (z != std::numeric_limits<double>::max()) finite_z.push_back(z);
    }

    if (finite_z.empty()) {
      RCLCPP_WARN(get_logger(), "Skipping z map image save because no finite z cells are available");
      return;
    }

    auto quantile_value = [](std::vector<double> values, double quantile) {
      quantile = std::clamp(quantile, 0.0, 1.0);
      const auto nth = static_cast<std::size_t>(std::round((values.size() - 1) * quantile));
      std::nth_element(values.begin(), values.begin() + nth, values.end());
      return values[nth];
    };

    const double min_z = *std::min_element(finite_z.begin(), finite_z.end());
    const double max_z = *std::max_element(finite_z.begin(), finite_z.end());
    const double low_quantile = std::clamp(z_color_min_quantile_, 0.0, 1.0);
    const double high_quantile = std::clamp(z_color_max_quantile_, low_quantile, 1.0);
    const bool fixed_color_range = z_color_max_ > z_color_min_;
    double color_min_z = fixed_color_range ? z_color_min_ : quantile_value(finite_z, low_quantile);
    double color_max_z = fixed_color_range ? z_color_max_ : quantile_value(finite_z, high_quantile);
    if (color_max_z <= color_min_z) color_max_z = color_min_z + 1.0;

    const std::filesystem::path base(save_path_);
    const std::string image_path = save_path_ + "_z.ppm";
    const std::string colorbar_path = save_path_ + "_z_colorbar.ppm";
    const std::string yaml_path = save_path_ + "_z.yaml";

    auto write_color = [](std::ofstream &image, unsigned char r, unsigned char g, unsigned char b) {
      const unsigned char pixel[3] = {r, g, b};
      image.write(reinterpret_cast<const char *>(pixel), 3);
    };

    auto color_for_z = [](double normalized, unsigned char &r, unsigned char &g, unsigned char &b) {
      normalized = std::clamp(normalized, 0.0, 1.0);
      const double scaled = normalized * 4.0;
      const int band = static_cast<int>(std::floor(scaled));
      const double t = scaled - static_cast<double>(band);
      const auto lerp = [](double a, double c, double ratio) {
        return static_cast<unsigned char>(std::round(a + (c - a) * ratio));
      };

      if (band <= 0) {
        r = 0;
        g = lerp(0, 255, t);
        b = 255;
      } else if (band == 1) {
        r = 0;
        g = 255;
        b = lerp(255, 0, t);
      } else if (band == 2) {
        r = lerp(0, 255, t);
        g = 255;
        b = 0;
      } else if (band == 3) {
        r = 255;
        g = lerp(255, 0, t);
        b = 0;
      } else {
        r = 255;
        g = 0;
        b = 0;
      }
    };

    auto normalized_z = [color_min_z, color_max_z](double z) {
      return (z - color_min_z) / (color_max_z - color_min_z);
    };

    std::size_t z_cells_below_color_min = 0;
    std::size_t z_cells_inside_color_range = 0;
    std::size_t z_cells_above_color_max = 0;

    std::ofstream image(image_path, std::ios::binary);
    image << "P6\n# CREATOR: pcd2grid z height image, color range in rainbow, out-of-range gray\n"
          << map.info.width << " " << map.info.height << "\n255\n";
    for (int y = static_cast<int>(map.info.height) - 1; y >= 0; --y) {
      for (std::uint32_t x = 0; x < map.info.width; ++x) {
        const auto index = static_cast<std::size_t>(y) * map.info.width + x;
        if (ground[index] == std::numeric_limits<double>::max()) {
          write_color(image, 245, 245, 245);
          continue;
        }

        if (ground[index] < color_min_z) {
          ++z_cells_below_color_min;
          write_color(image, 185, 185, 185);
          continue;
        }
        if (ground[index] > color_max_z) {
          ++z_cells_above_color_max;
          write_color(image, 90, 90, 90);
          continue;
        }

        ++z_cells_inside_color_range;
        unsigned char r = 0;
        unsigned char g = 0;
        unsigned char b = 0;
        color_for_z(normalized_z(ground[index]), r, g, b);
        write_color(image, r, g, b);
      }
    }
    image.close();

    constexpr std::uint32_t colorbar_width = 220;
    constexpr std::uint32_t colorbar_height = 512;
    constexpr std::uint32_t gradient_width = 64;
    std::vector<unsigned char> colorbar(colorbar_width * colorbar_height * 3, 255);

    auto set_pixel = [&](std::uint32_t x, std::uint32_t y, unsigned char r, unsigned char g, unsigned char b) {
      if (x >= colorbar_width || y >= colorbar_height) return;
      const auto index = (static_cast<std::size_t>(y) * colorbar_width + x) * 3;
      colorbar[index] = r;
      colorbar[index + 1] = g;
      colorbar[index + 2] = b;
    };

    auto draw_hline = [&](std::uint32_t x0, std::uint32_t x1, std::uint32_t y,
                          unsigned char r, unsigned char g, unsigned char b) {
      for (std::uint32_t x = x0; x <= x1 && x < colorbar_width; ++x) set_pixel(x, y, r, g, b);
    };

    auto glyph_rows = [](char c) {
      switch (c) {
        case '0': return std::vector<const char *> {"111", "101", "101", "101", "101", "101", "111"};
        case '1': return std::vector<const char *> {"010", "110", "010", "010", "010", "010", "111"};
        case '2': return std::vector<const char *> {"111", "001", "001", "111", "100", "100", "111"};
        case '3': return std::vector<const char *> {"111", "001", "001", "111", "001", "001", "111"};
        case '4': return std::vector<const char *> {"101", "101", "101", "111", "001", "001", "001"};
        case '5': return std::vector<const char *> {"111", "100", "100", "111", "001", "001", "111"};
        case '6': return std::vector<const char *> {"111", "100", "100", "111", "101", "101", "111"};
        case '7': return std::vector<const char *> {"111", "001", "001", "010", "010", "010", "010"};
        case '8': return std::vector<const char *> {"111", "101", "101", "111", "101", "101", "111"};
        case '9': return std::vector<const char *> {"111", "101", "101", "111", "001", "001", "111"};
        case '-': return std::vector<const char *> {"000", "000", "000", "111", "000", "000", "000"};
        case '.': return std::vector<const char *> {"000", "000", "000", "000", "000", "000", "010"};
        case 'm': return std::vector<const char *> {"00000", "00000", "11010", "10101", "10101", "10101", "10101"};
        case ' ': return std::vector<const char *> {"000", "000", "000", "000", "000", "000", "000"};
        default: return std::vector<const char *> {"000", "000", "000", "000", "000", "000", "000"};
      }
    };

    auto draw_text = [&](std::uint32_t x, std::uint32_t y, const std::string &text,
                         unsigned char r, unsigned char g, unsigned char b) {
      constexpr std::uint32_t scale = 3;
      std::uint32_t cursor = x;
      for (const char c : text) {
        const auto rows = glyph_rows(c);
        const std::uint32_t glyph_width = static_cast<std::uint32_t>(std::string(rows[0]).size());
        for (std::uint32_t gy = 0; gy < rows.size(); ++gy) {
          for (std::uint32_t gx = 0; gx < glyph_width; ++gx) {
            if (rows[gy][gx] != '1') continue;
            for (std::uint32_t sy = 0; sy < scale; ++sy) {
              for (std::uint32_t sx = 0; sx < scale; ++sx) {
                set_pixel(cursor + gx * scale + sx, y + gy * scale + sy, r, g, b);
              }
            }
          }
        }
        cursor += (glyph_width + 1) * scale;
      }
    };

    auto label_for_z = [](double z) {
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), "%.2fm", z);
      return std::string(buffer);
    };

    for (std::uint32_t row = 0; row < colorbar_height; ++row) {
      const double normalized = 1.0 - static_cast<double>(row) / static_cast<double>(colorbar_height - 1);
      unsigned char r = 0;
      unsigned char g = 0;
      unsigned char b = 0;
      color_for_z(normalized, r, g, b);
      for (std::uint32_t x = 0; x < gradient_width; ++x) set_pixel(x, row, r, g, b);
    }

    const std::vector<double> ticks = {0.0, 0.25, 0.5, 0.75, 1.0};
    for (const auto tick : ticks) {
      const auto row = static_cast<std::uint32_t>(std::round((1.0 - tick) * (colorbar_height - 1)));
      draw_hline(gradient_width, gradient_width + 26, row, 0, 0, 0);
      if (row > 0) draw_hline(gradient_width, gradient_width + 18, row - 1, 0, 0, 0);
      const double tick_z = color_min_z + tick * (color_max_z - color_min_z);
      const auto label_y = row > 14 ? std::min<std::uint32_t>(row - 10, colorbar_height - 24) : 0;
      draw_text(gradient_width + 34, label_y, label_for_z(tick_z), 0, 0, 0);
    }

    std::ofstream colorbar_file(colorbar_path, std::ios::binary);
    colorbar_file << "P6\n# CREATOR: pcd2grid z colorbar with meter ticks, top high bottom low\n"
                  << colorbar_width << " " << colorbar_height << "\n255\n";
    colorbar_file.write(reinterpret_cast<const char *>(colorbar.data()), static_cast<std::streamsize>(colorbar.size()));
    colorbar_file.close();

    std::ofstream yaml(yaml_path);
    yaml << "image: " << base.filename().string() << "_z.ppm\n"
         << "colorbar: " << base.filename().string() << "_z_colorbar.ppm\n"
         << "resolution: " << map.info.resolution << "\n"
         << "width: " << map.info.width << "\n"
         << "height: " << map.info.height << "\n"
         << "origin: [" << map.info.origin.position.x << ", "
         << map.info.origin.position.y << ", 0.0]\n"
         << "z_unit: meter\n"
         << "z_definition: lowest filtered point z in each 2d grid cell minus half filter_leaf_size_m\n"
         << "z_data_min: " << min_z << "\n"
         << "z_data_max: " << max_z << "\n"
         << "z_color_min: " << color_min_z << "\n"
         << "z_color_max: " << color_max_z << "\n"
         << "z_color_mode: " << (fixed_color_range ? "fixed" : "quantile") << "\n"
         << "z_color_min_quantile: " << low_quantile << "\n"
         << "z_color_max_quantile: " << high_quantile << "\n"
         << "z_cells_below_color_min: " << z_cells_below_color_min << "\n"
         << "z_cells_inside_color_range: " << z_cells_inside_color_range << "\n"
         << "z_cells_above_color_max: " << z_cells_above_color_max << "\n"
         << "colorbar_ticks_m: [" << color_min_z << ", "
         << color_min_z + 0.25 * (color_max_z - color_min_z) << ", "
         << color_min_z + 0.5 * (color_max_z - color_min_z) << ", "
         << color_min_z + 0.75 * (color_max_z - color_min_z) << ", "
         << color_max_z << "]\n"
         << "color_scale: blue low, cyan, green, yellow, red high\n"
         << "below_color_min_rgb: [185, 185, 185]\n"
         << "above_color_max_rgb: [90, 90, 90]\n"
         << "unknown_color_rgb: [245, 245, 245]\n"
         << "note: z image colors only cells within z_color_min/z_color_max; cells outside that range are gray so they do not saturate the diagnostic view\n";
    yaml.close();

    RCLCPP_INFO(get_logger(),
                "Z color range [%.3f, %.3f] m: below=%zu, inside=%zu, above=%zu finite cells",
                color_min_z, color_max_z, z_cells_below_color_min, z_cells_inside_color_range,
                z_cells_above_color_max);
    RCLCPP_INFO(get_logger(), "Saved %s, %s and %s", image_path.c_str(), colorbar_path.c_str(), yaml_path.c_str());
  }


  std::string file_path_, save_path_, frame_id_;
  double leaf_size_, point_min_z_, point_max_z_;
  double occupancy_min_z_, occupancy_max_z_, resolution_;
  double pgm_z_min_, pgm_z_max_;
  double ground_grid_resolution_, ground_height_threshold_, ground_height_quantile_;
  double z_color_min_, z_color_max_, z_color_min_quantile_, z_color_max_quantile_;
  int ground_neighbor_radius_, ground_min_points_per_cell_;
  bool ground_relative_, remove_ground_, compress_map_, latch_, auto_save_, save_z_map_, auto_exit_;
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
