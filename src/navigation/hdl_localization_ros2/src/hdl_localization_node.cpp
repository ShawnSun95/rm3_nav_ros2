#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pclomp/ndt_omp.h>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_broadcaster.h>

using namespace std::chrono_literals;

class HdlLocalization : public rclcpp::Node {
  using PointT = pcl::PointXYZI;
  using Cloud = pcl::PointCloud<PointT>;
public:
  HdlLocalization() : Node("hdl_localization"), tf_broadcaster_(this) {
    points_topic_ = declare_parameter("points_topic", std::string("/velodyne_points"));
    imu_topic_ = declare_parameter("imu_topic", std::string("/imu/data"));
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    lidar_frame_ = declare_parameter("lidar_frame", std::string("velodyne"));
    odom_topic_ = declare_parameter("odom_topic", std::string("/ndt/odom"));
    wheel_odom_topic_ = declare_parameter("wheel_odom_topic", std::string("/wheel/odom"));
    use_imu_ = declare_parameter("use_imu", true);
    invert_gyro_ = declare_parameter("invert_imu_gyro", false);
    lidar_timeout_ms_ = declare_parameter("lidar_timeout_ms", 9999);
    imu_timeout_ms_ = declare_parameter("imu_timeout_ms", 9999);
    leaf_ = declare_parameter("downsample_resolution", 1.0);
    status_corr_dist_ = declare_parameter("status_max_correspondence_dist", 0.5);
    status_valid_dist_ = declare_parameter("status_max_valid_point_dist", 25.0);
    tf_future_offset_sec_ = declare_parameter("tf_future_offset_sec", 0.2);
    wheel_odom_buffer_sec_ = declare_parameter("wheel_odom_buffer_sec", 3.0);
    wheel_odom_tolerance_sec_ = declare_parameter("wheel_odom_tolerance_sec", 0.15);

    ndt_.setResolution(declare_parameter("ndt_resolution", 2.0));
    ndt_.setTransformationEpsilon(declare_parameter("transformation_epsilon", 0.01));
    ndt_.setMaximumIterations(declare_parameter("maximum_iterations", 64));
    const auto method = declare_parameter("ndt_neighbor_search_method", std::string("DIRECT7"));
    if (method == "DIRECT1") ndt_.setNeighborhoodSearchMethod(pclomp::DIRECT1);
    else if (method == "DIRECT7") ndt_.setNeighborhoodSearchMethod(pclomp::DIRECT7);
    else ndt_.setNeighborhoodSearchMethod(pclomp::KDTREE);

    const auto t = declare_parameter("lidar_to_base_translation", std::vector<double>{0.24,0,0.46});
    const auto r = declare_parameter("lidar_to_base_rpy", std::vector<double>{0,0,0});
    lidar_to_base_ = Eigen::Affine3f::Identity();
    lidar_to_base_.translation() = Eigen::Vector3f(t.at(0),t.at(1),t.at(2));
    lidar_to_base_.linear() = (Eigen::AngleAxisf(r.at(2),Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(r.at(1),Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(r.at(0),Eigen::Vector3f::UnitX())).matrix();

    const auto p = declare_parameter("init_pos", std::vector<double>{0,0,0});
    const auto q = declare_parameter("init_ori", std::vector<double>{0,0,0,1});
    pose_ = Eigen::Matrix4f::Identity();
    pose_.block<3,3>(0,0) = Eigen::Quaternionf(q.at(3),q.at(0),q.at(1),q.at(2)).normalized().toRotationMatrix();
    pose_.block<3,1>(0,3) = Eigen::Vector3f(p.at(0),p.at(1),p.at(2));
    initialized_ = declare_parameter("specify_init_pose", true);

    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/globalmap", rclcpp::QoS(1).transient_local().reliable());
    aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/aligned_points", rclcpp::SensorDataQoS());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/hdl_status", 10);
    localization_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    imu_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    wheel_odom_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions localization_options;
    localization_options.callback_group = localization_group_;
    rclcpp::SubscriptionOptions imu_options;
    imu_options.callback_group = imu_group_;
    rclcpp::SubscriptionOptions wheel_odom_options;
    wheel_odom_options.callback_group = wheel_odom_group_;
    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10, std::bind(&HdlLocalization::initial_pose, this, std::placeholders::_1),
      localization_options);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&HdlLocalization::imu, this, std::placeholders::_1), imu_options);
    wheel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(wheel_odom_topic_, 20,
      std::bind(&HdlLocalization::wheel_odom, this, std::placeholders::_1), wheel_odom_options);

    const auto map_path = declare_parameter("globalmap_pcd", std::string(""));
    load_map(map_path);
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(points_topic_, rclcpp::SensorDataQoS(),
      std::bind(&HdlLocalization::points, this, std::placeholders::_1), localization_options);
    tf_timer_ = create_wall_timer(50ms, std::bind(&HdlLocalization::broadcast_pose_tf, this));
  }

private:
  void load_map(const std::string &path) {
    auto raw = std::make_shared<Cloud>();
    if (path.empty() || pcl::io::loadPCDFile<PointT>(path, *raw) < 0 || raw->empty()) {
      RCLCPP_ERROR(get_logger(), "Cannot load non-empty PCD map: %s", path.c_str());
      return;
    }
    pcl::VoxelGrid<PointT> vg;
    vg.setLeafSize(0.1f,0.1f,0.1f); vg.setInputCloud(raw);
    map_ = std::make_shared<Cloud>(); vg.filter(*map_);
    ndt_.setInputTarget(map_);
    status_tree_ = std::make_shared<pcl::KdTreeFLANN<PointT>>();
    status_tree_->setInputCloud(map_);
    map_ready_ = true;
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*map_, msg); msg.header.frame_id=map_frame_; msg.header.stamp=now(); map_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Loaded map %s: %zu -> %zu points", path.c_str(), raw->size(), map_->size());
  }

  void initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    const auto &p=msg->pose.pose.position; const auto &q=msg->pose.pose.orientation;
    std::lock_guard<std::mutex> lock(mutex_);
    pose_=Eigen::Matrix4f::Identity();
    pose_.block<3,3>(0,0)=Eigen::Quaternionf(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
    pose_.block<3,1>(0,3)=Eigen::Vector3f(p.x,p.y,p.z);
    initialized_=true; accumulated_yaw_=0.0; map_to_odom_valid_=false;
    RCLCPP_INFO(get_logger(), "Initial pose updated from /initialpose");
  }

  void imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    if (!use_imu_) return;
    const rclcpp::Time stamp(msg->header.stamp);
    if ((now()-stamp).seconds()*1000.0 > imu_timeout_ms_) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (last_imu_stamp_.nanoseconds()!=0 && stamp>last_imu_stamp_) {
      const double dt=(stamp-last_imu_stamp_).seconds();
      if (dt<0.2) accumulated_yaw_ += (invert_gyro_?-1.0:1.0)*msg->angular_velocity.z*dt;
    }
    latest_gyro_=msg->angular_velocity.z; last_imu_stamp_=stamp;
  }

  void wheel_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    Eigen::Matrix4f odom_to_base = Eigen::Matrix4f::Identity();
    odom_to_base.block<3,3>(0,0) =
      Eigen::Quaternionf(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    odom_to_base.block<3,1>(0,3) = Eigen::Vector3f(p.x, p.y, p.z);
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0) stamp = now();
    std::lock_guard<std::mutex> lock(mutex_);
    latest_odom_to_base_ = odom_to_base;
    wheel_odom_valid_ = true;
    if (!wheel_odom_history_.empty() && stamp < wheel_odom_history_.back().stamp) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Wheel odometry timestamp moved backwards; resetting interpolation buffer");
      wheel_odom_history_.clear();
    }
    if (!wheel_odom_history_.empty() && stamp == wheel_odom_history_.back().stamp) {
      wheel_odom_history_.back().pose = odom_to_base;
    } else {
      wheel_odom_history_.push_back({stamp, odom_to_base});
    }
    while (wheel_odom_history_.size() > 2 &&
      (stamp - wheel_odom_history_.front().stamp).seconds() > wheel_odom_buffer_sec_)
    {
      wheel_odom_history_.pop_front();
    }
  }

  static Eigen::Matrix4f interpolate_pose(
    const Eigen::Matrix4f &a, const Eigen::Matrix4f &b, float ratio)
  {
    Eigen::Matrix4f result = Eigen::Matrix4f::Identity();
    const Eigen::Quaternionf qa(a.block<3,3>(0,0));
    const Eigen::Quaternionf qb(b.block<3,3>(0,0));
    result.block<3,3>(0,0) = qa.slerp(ratio, qb).normalized().toRotationMatrix();
    result.block<3,1>(0,3) =
      (1.0f - ratio) * a.block<3,1>(0,3) + ratio * b.block<3,1>(0,3);
    return result;
  }

  // Must be called with mutex_ held. Matching wheel odometry to the lidar
  // timestamp prevents turn-rate motion between acquisition and processing
  // from being folded into the NDT map correction.
  bool wheel_pose_at(const rclcpp::Time &stamp, Eigen::Matrix4f &pose) const {
    if (wheel_odom_history_.empty()) return false;
    if (stamp <= wheel_odom_history_.front().stamp) {
      if ((wheel_odom_history_.front().stamp - stamp).seconds() > wheel_odom_tolerance_sec_)
        return false;
      pose = wheel_odom_history_.front().pose;
      return true;
    }
    if (stamp >= wheel_odom_history_.back().stamp) {
      if ((stamp - wheel_odom_history_.back().stamp).seconds() > wheel_odom_tolerance_sec_)
        return false;
      pose = wheel_odom_history_.back().pose;
      return true;
    }
    const auto upper = std::lower_bound(
      wheel_odom_history_.begin(), wheel_odom_history_.end(), stamp,
      [](const OdomSample &sample, const rclcpp::Time &time) {return sample.stamp < time;});
    const auto lower = std::prev(upper);
    const double span = (upper->stamp - lower->stamp).seconds();
    if (span <= 0.0) {
      pose = lower->pose;
      return true;
    }
    const float ratio = static_cast<float>((stamp - lower->stamp).seconds() / span);
    pose = interpolate_pose(lower->pose, upper->pose, ratio);
    return true;
  }

  void points(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const auto callback_begin = std::chrono::steady_clock::now();
    if (!map_ready_ || !initialized_) return;
    const rclcpp::Time stamp(msg->header.stamp);
    if ((now()-stamp).seconds()*1000.0 > lidar_timeout_ms_) return;
    auto lidar=std::make_shared<Cloud>(); pcl::fromROSMsg(*msg,*lidar);
    if (lidar->empty()) return;
    auto base=std::make_shared<Cloud>(); pcl::transformPointCloud(*lidar,*base,lidar_to_base_);
    pcl::VoxelGrid<PointT> vg; vg.setLeafSize(leaf_,leaf_,leaf_); vg.setInputCloud(base);
    auto filtered=std::make_shared<Cloud>(); vg.filter(*filtered);

    Eigen::Matrix4f guess;
    Eigen::Matrix4f odom_to_base = Eigen::Matrix4f::Identity();
    bool have_odom_to_base = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      have_odom_to_base = wheel_pose_at(stamp, odom_to_base);
      guess = have_odom_to_base && map_to_odom_valid_
        ? map_to_odom_ * odom_to_base : pose_;
      if (!have_odom_to_base && use_imu_ && std::abs(accumulated_yaw_)<0.8)
        guess.block<3,3>(0,0) *= Eigen::AngleAxisf(accumulated_yaw_,Eigen::Vector3f::UnitZ()).toRotationMatrix();
      accumulated_yaw_=0.0;
    }
    const auto ndt_begin = std::chrono::steady_clock::now();
    auto aligned=std::make_shared<Cloud>(); ndt_.setInputSource(filtered); ndt_.align(*aligned,guess);
    const auto ndt_end = std::chrono::steady_clock::now();
    if (!ndt_.hasConverged()) RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"NDT did not converge");
    Eigen::Matrix4f map_to_base = ndt_.getFinalTransformation();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pose_ = map_to_base;
      if (have_odom_to_base) {
        map_to_odom_ = map_to_base * odom_to_base.inverse();
        map_to_odom_valid_ = true;
      }
    }
    sensor_msgs::msg::PointCloud2 aligned_msg; pcl::toROSMsg(*aligned,aligned_msg);
    aligned_msg.header.stamp=msg->header.stamp; aligned_msg.header.frame_id=map_frame_; aligned_pub_->publish(aligned_msg);
    publish_pose(stamp, map_to_base);

    double status_ms = 0.0;
    if (status_pub_->get_subscription_count() > 0) {
      const auto status_begin = std::chrono::steady_clock::now();
      publish_status(stamp, aligned);
      const auto status_end = std::chrono::steady_clock::now();
      status_ms = std::chrono::duration<double, std::milli>(status_end - status_begin).count();
    }

    const auto callback_end = std::chrono::steady_clock::now();
    const double ndt_ms =
      std::chrono::duration<double, std::milli>(ndt_end - ndt_begin).count();
    const double total_ms =
      std::chrono::duration<double, std::milli>(callback_end - callback_begin).count();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Localization timing: total=%.1f ms, ndt=%.1f ms, status=%.1f ms, "
      "scan_points=%zu, filtered_points=%zu, map_points=%zu",
      total_ms, ndt_ms, status_ms, lidar->size(), filtered->size(), map_->size());
    if (total_ms > 300.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Localization callback took %.1f ms; delayed TF publication is likely", total_ms);
    }
  }

  void publish_pose(const rclcpp::Time &stamp, const Eigen::Matrix4f &map_to_base) {
    double latest_gyro;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_gyro = latest_gyro_;
    }
    nav_msgs::msg::Odometry odom; odom.header.stamp=stamp; odom.header.frame_id=map_frame_; odom.child_frame_id=base_frame_;
    const Eigen::Quaternionf q(map_to_base.block<3,3>(0,0));
    odom.pose.pose.position.x=map_to_base(0,3); odom.pose.pose.position.y=map_to_base(1,3); odom.pose.pose.position.z=map_to_base(2,3);
    odom.pose.pose.orientation.x=q.x(); odom.pose.pose.orientation.y=q.y(); odom.pose.pose.orientation.z=q.z(); odom.pose.pose.orientation.w=q.w();
    odom.twist.twist.angular.z=latest_gyro; odom_pub_->publish(odom);
  }

  void broadcast_pose_tf() {
    Eigen::Matrix4f map_to_base;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!map_ready_ || !initialized_) return;
      map_to_base = map_to_odom_valid_ && wheel_odom_valid_
        ? map_to_odom_ * latest_odom_to_base_ : pose_;
    }
    const Eigen::Isometry3d map_to_base_isometry(map_to_base.cast<double>());
    auto tf = tf2::eigenToTransform(map_to_base_isometry);
    tf.header.stamp = now() + rclcpp::Duration::from_seconds(tf_future_offset_sec_);
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = base_frame_;
    tf_broadcaster_.sendTransform(tf);
  }

  void publish_status(const rclcpp::Time &stamp, const Cloud::Ptr &aligned) {
    std::vector<int> ids(1); std::vector<float> d2(1); size_t valid=0,inliers=0; double error=0;
    for (const auto &pt:*aligned) {
      if (pt.getVector3fMap().norm()>status_valid_dist_) continue; ++valid;
      if (status_tree_ && status_tree_->nearestKSearch(pt,1,ids,d2)>0 &&
          d2[0]<status_corr_dist_*status_corr_dist_) {++inliers; error+=d2[0];}
    }
    diagnostic_msgs::msg::DiagnosticArray out; out.header.stamp=stamp;
    diagnostic_msgs::msg::DiagnosticStatus st; st.name="hdl_localization/scan_matching";
    st.level=ndt_.hasConverged()?st.OK:st.WARN; st.message=ndt_.hasConverged()?"converged":"not converged";
    auto add=[&](const std::string &k,double v){diagnostic_msgs::msg::KeyValue x;x.key=k;x.value=std::to_string(v);st.values.push_back(x);};
    add("fitness_score",ndt_.getFitnessScore()); add("matching_error",inliers?error/inliers:INFINITY);
    add("inlier_fraction",valid?static_cast<double>(inliers)/valid:0.0); add("iterations",ndt_.getFinalNumIteration());
    out.status.push_back(st); status_pub_->publish(out);
  }

  std::string points_topic_,imu_topic_,wheel_odom_topic_,map_frame_,odom_frame_,base_frame_,lidar_frame_,odom_topic_;
  bool use_imu_,invert_gyro_,initialized_{false},map_ready_{false};
  int lidar_timeout_ms_,imu_timeout_ms_;
  double leaf_,status_corr_dist_,status_valid_dist_,tf_future_offset_sec_;
  double wheel_odom_buffer_sec_,wheel_odom_tolerance_sec_;
  double accumulated_yaw_{0},latest_gyro_{0}; rclcpp::Time last_imu_stamp_{0,0,RCL_ROS_TIME};
  Eigen::Affine3f lidar_to_base_; Eigen::Matrix4f pose_;
  Eigen::Matrix4f map_to_odom_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f latest_odom_to_base_{Eigen::Matrix4f::Identity()};
  struct OdomSample {
    rclcpp::Time stamp;
    Eigen::Matrix4f pose;
  };
  std::deque<OdomSample> wheel_odom_history_;
  bool map_to_odom_valid_{false},wheel_odom_valid_{false}; std::mutex mutex_;
  pclomp::NormalDistributionsTransform<PointT,PointT> ndt_; Cloud::Ptr map_;
  pcl::KdTreeFLANN<PointT>::Ptr status_tree_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  rclcpp::CallbackGroup::SharedPtr localization_group_, imu_group_, wheel_odom_group_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_,aligned_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node = std::make_shared<HdlLocalization>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
