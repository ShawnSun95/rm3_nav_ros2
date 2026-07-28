#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

struct EIGEN_ALIGN16 RsPointXYZIRT {
  PCL_ADD_POINT4D;
  float intensity;
  std::uint16_t ring;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

POINT_CLOUD_REGISTER_POINT_STRUCT(
  RsPointXYZIRT,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
  (std::uint16_t, ring, ring)(double, timestamp, timestamp))

struct EIGEN_ALIGN16 VelodynePointXYZIRT {
  PCL_ADD_POINT4D;
  PCL_ADD_INTENSITY;
  std::uint16_t ring;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

POINT_CLOUD_REGISTER_POINT_STRUCT(
  VelodynePointXYZIRT,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
  (std::uint16_t, ring, ring)(float, time, time))

class RsToVelodyne final : public rclcpp::Node {
public:
  RsToVelodyne() : Node("rs_to_velodyne") {
    const auto input = declare_parameter<std::string>("input_topic", "/rslidar_points");
    const auto output = declare_parameter<std::string>("output_topic", "/velodyne_points");
    const auto frame = declare_parameter<std::string>("output_frame", "velodyne");
    output_frame_ = frame;

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input, rclcpp::SensorDataQoS(),
      std::bind(&RsToVelodyne::convert, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Converting RoboSense XYZIRT %s -> %s", input.c_str(), output.c_str());
  }

private:
  void convert(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    pcl::PointCloud<RsPointXYZIRT> input;
    pcl::fromROSMsg(*msg, input);
    if (input.empty()) return;

    pcl::PointCloud<VelodynePointXYZIRT> output;
    output.reserve(input.size());
    const double first_timestamp = input.front().timestamp;
    for (const auto &point : input) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      VelodynePointXYZIRT converted;
      converted.x = point.x;
      converted.y = point.y;
      converted.z = point.z;
      converted.intensity = point.intensity;
      converted.ring = point.ring;
      converted.time = static_cast<float>(point.timestamp - first_timestamp);
      output.push_back(converted);
    }
    output.is_dense = true;
    output.height = 1;
    output.width = static_cast<std::uint32_t>(output.size());

    sensor_msgs::msg::PointCloud2 result;
    pcl::toROSMsg(output, result);
    result.header = msg->header;
    result.header.frame_id = output_frame_;
    pub_->publish(result);
  }

  std::string output_frame_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RsToVelodyne>());
  rclcpp::shutdown();
  return 0;
}
