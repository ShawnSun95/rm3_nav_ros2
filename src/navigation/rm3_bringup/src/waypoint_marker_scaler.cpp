#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class WaypointMarkerScaler : public rclcpp::Node
{
public:
  WaypointMarkerScaler()
  : Node("waypoint_marker_scaler")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/waypoints");
    const auto output_topic =
      declare_parameter<std::string>("output_topic", "/waypoints_scaled");
    scale_factor_ = declare_parameter<double>("scale_factor", 2.0);

    if (scale_factor_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "scale_factor must be positive; using 1.0");
      scale_factor_ = 1.0;
    }

    publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(output_topic, 10);
    subscription_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      input_topic, 10,
      [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr message) {
        auto scaled = *message;
        for (auto & marker : scaled.markers) {
          marker.scale.x *= scale_factor_;
          marker.scale.y *= scale_factor_;
          marker.scale.z *= scale_factor_;
        }
        publisher_->publish(scaled);
      });

    RCLCPP_INFO(
      get_logger(), "Scaling waypoint markers from %s to %s by %.2fx",
      input_topic.c_str(), output_topic.c_str(), scale_factor_);
  }

private:
  double scale_factor_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointMarkerScaler>());
  rclcpp::shutdown();
  return 0;
}
