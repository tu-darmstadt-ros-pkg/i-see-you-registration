#pragma once

#include "multi_robot_lidar_registration/config.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <string>
#include <vector>

namespace mrlr {

/// Collects one scan per robot from its point cloud topic: the messages of
/// `accumulate` seconds merged into one cloud, plus the mean acceleration if
/// an IMU topic is configured. The robots have to stand still meanwhile.
class ScanCollector {
 public:
  /// Subscribes to the topics of every robot that has one. The scans fill up
  /// while the node is spun.
  ScanCollector(rclcpp::Node& node, const std::vector<RobotConfig>& robots);

  /// Names of the robots whose scan is not complete yet.
  std::vector<std::string> missing() const;
  /// One line per robot with a topic, describing what has arrived so far.
  std::vector<std::string> status() const;

  /// Stops listening. Call once nothing is missing, before reading the scans.
  void finish();

  /// The collected scan of robot `index` and the frame its messages were in.
  /// Only valid for robots with a topic, after `finish()`.
  const RawScan& scan(std::size_t index) const { return slots_[index].scan; }
  const std::string& frame_id(std::size_t index) const { return slots_[index].frame_id; }

 private:
  struct Slot {
    std::string name;
    bool active = false;  ///< robot has a topic
    std::string topic;
    std::string imu_topic;
    int messages = 0;
    double accumulate = 0.0;
    bool wants_imu = false;
    bool cloud_done = false;
    rclcpp::Time first_message;
    RawScan scan;
    std::string frame_id;
    Eigen::Vector3d acceleration_sum = Eigen::Vector3d::Zero();
    int acceleration_count = 0;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;

    bool done() const { return !active || (cloud_done && (!wants_imu || acceleration_count > 0)); }
  };

  void on_cloud(Slot& slot, const sensor_msgs::msg::PointCloud2& msg);

  rclcpp::Node& node_;
  std::vector<Slot> slots_;
};

}  // namespace mrlr
