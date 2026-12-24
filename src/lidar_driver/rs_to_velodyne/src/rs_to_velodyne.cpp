#include <cmath>
#include <cstring>
#include <cstdint>
#include <memory>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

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
    const auto front_topic = declare_parameter<std::string>("front_topic", "");
    front_min_x_ = static_cast<float>(declare_parameter<double>("front_min_x", 0.0));
    if (!front_topic.empty()) {
      front_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        front_topic, rclcpp::SensorDataQoS());
      sensor_msgs::PointCloud2Modifier fields(front_);
      fields.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                    "z", 1, sensor_msgs::msg::PointField::FLOAT32);
      front_.height = 1;
      front_.is_dense = true;
      front_.header.frame_id = output_frame_;
    }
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

    const bool send_front = front_pub_ && front_pub_->get_subscription_count() > 0;
    if (send_front) {
      front_.data.clear();
      front_.data.reserve(input.size() * front_.point_step);
    }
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
      if (send_front && point.x >= front_min_x_) {
        // PCL_ADD_POINT4D stores xyz in the first three contiguous floats.
        const auto offset = front_.data.size();
        front_.data.resize(offset + front_.point_step);
        std::memcpy(front_.data.data() + offset, point.data, 3 * sizeof(float));
      }
    }
    if (send_front) {
      front_.header.stamp = msg->header.stamp;
      front_.row_step = front_.data.size();
      front_.width = front_.row_step / front_.point_step;
      front_pub_->publish(front_);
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

  float front_min_x_;
  sensor_msgs::msg::PointCloud2 front_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr front_pub_;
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
