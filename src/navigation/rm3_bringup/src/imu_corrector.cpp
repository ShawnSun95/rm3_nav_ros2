#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuCorrector final : public rclcpp::Node {
public:
  ImuCorrector() : Node("imu_corrector") {
    frequency_ = declare_parameter<double>("imu_frequency", 125.0);
    input_ = declare_parameter<std::string>("input_topic", "/imu/data_raw");
    output_ = declare_parameter<std::string>("output_topic", "/imu/data");
    // FAST-LIO subscribes to IMU with the default reliable QoS. Publish the
    // corrected stream reliably so the endpoints can match without changing
    // FAST-LIO itself.
    pub_ = create_publisher<sensor_msgs::msg::Imu>(output_, rclcpp::QoS(10).reliable());
    sub_ = create_subscription<sensor_msgs::msg::Imu>(input_, rclcpp::SensorDataQoS(),
      std::bind(&ImuCorrector::callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "IMU correction: %s -> %s (integral scale %.1f Hz)",
                input_.c_str(), output_.c_str(), frequency_);
  }
private:
  static void rotate_cov(std::array<double, 9> &c) {
    if (c[0] == -1.0) return;
    const auto old = c;
    c = {old[4], -old[3], old[5], -old[1], old[0], -old[2], old[7], -old[6], old[8]};
  }
  void callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    auto out = *msg;
    // Preserve the working ROS 1 pipeline: the ByNav RAWIMUSX driver output
    // carries one extra IMU-rate factor. Remove it while rotating
    // right-forward-up into ROS forward-left-up.
    out.linear_acceleration.x = msg->linear_acceleration.y / frequency_;
    out.linear_acceleration.y = -msg->linear_acceleration.x / frequency_;
    out.linear_acceleration.z = msg->linear_acceleration.z / frequency_;
    out.angular_velocity.x = msg->angular_velocity.y / frequency_;
    out.angular_velocity.y = -msg->angular_velocity.x / frequency_;
    out.angular_velocity.z = msg->angular_velocity.z / frequency_;

    // Preserve the ROS 1 correction: body frame right-forward-up -> forward-left-up.
    double x=msg->orientation.x, y=msg->orientation.y, z=msg->orientation.z, w=msg->orientation.w;
    const double n = std::sqrt(x*x+y*y+z*z+w*w);
    if (n < 1e-12) { x=0; y=0; z=0; w=1; } else { x/=n; y/=n; z/=n; w/=n; }
    const double s=std::sqrt(0.5), nx=x*s+y*s, ny=-x*s+y*s, nz=z*s+w*s, nw=-z*s+w*s;
    out.orientation.x=nx; out.orientation.y=ny; out.orientation.z=nz; out.orientation.w=nw;
    rotate_cov(out.orientation_covariance);
    rotate_cov(out.angular_velocity_covariance);
    rotate_cov(out.linear_acceleration_covariance);
    out.header.frame_id = "imu_link";
    pub_->publish(out);
  }
  double frequency_;
  std::string input_, output_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuCorrector>());
  rclcpp::shutdown();
  return 0;
}
