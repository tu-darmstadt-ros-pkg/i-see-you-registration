#include "scan_collector.hpp"

#include <pcl_conversions/pcl_conversions.h>


namespace mrlr {

ScanCollector::ScanCollector(rclcpp::Node& node, const std::vector<RobotConfig>& robots)
    : node_(node), slots_(robots.size()) {
  // Sensor drivers usually publish best effort; such a subscription also
  // receives from reliable publishers.
  const auto qos = rclcpp::SensorDataQoS().keep_last(100);

  for (std::size_t i = 0; i < robots.size(); ++i) {
    const RobotConfig& robot = robots[i];
    Slot& slot = slots_[i];  // slots_ is never resized, the reference stays valid
    slot.name = robot.name;
    if (robot.topic.empty()) continue;
    slot.active = true;
    slot.topic = robot.topic;
    slot.imu_topic = robot.imu_topic;
    slot.accumulate = robot.accumulate;
    slot.scan.cloud = std::make_shared<CloudT>();

    slot.cloud_sub = node.create_subscription<sensor_msgs::msg::PointCloud2>(
        robot.topic, qos,
        [this, &slot](const sensor_msgs::msg::PointCloud2& msg) { on_cloud(slot, msg); });
    if (!robot.imu_topic.empty()) {
      slot.wants_imu = true;
      slot.imu_sub = node.create_subscription<sensor_msgs::msg::Imu>(
          robot.imu_topic, qos, [&slot](const sensor_msgs::msg::Imu& msg) {
            if (slot.cloud_done && slot.acceleration_count > 0) return;
            const auto& a = msg.linear_acceleration;
            slot.acceleration_sum += Eigen::Vector3d(a.x, a.y, a.z);
            ++slot.acceleration_count;
          });
    }
  }
}

void ScanCollector::on_cloud(Slot& slot, const sensor_msgs::msg::PointCloud2& msg) {
  if (slot.cloud_done) return;
  if (slot.scan.cloud->empty()) {
    slot.first_message = node_.now();
    slot.frame_id = msg.header.frame_id;
  } else if (msg.header.frame_id != slot.frame_id) {
    RCLCPP_WARN_ONCE(node_.get_logger(), "%s: frame changed from '%s' to '%s' while accumulating",
                     slot.name.c_str(), slot.frame_id.c_str(), msg.header.frame_id.c_str());
  }
  CloudT part;
  pcl::fromROSMsg(msg, part);
  *slot.scan.cloud += part;
  ++slot.messages;
  slot.cloud_done = (node_.now() - slot.first_message).seconds() >= slot.accumulate;
}

void ScanCollector::finish() {
  for (auto& slot : slots_) {
    slot.cloud_sub.reset();
    slot.imu_sub.reset();
    if (slot.wants_imu && slot.acceleration_count > 0) {
      slot.scan.gravity = slot.acceleration_sum / slot.acceleration_count;
    }
  }
}

std::vector<std::string> ScanCollector::status() const {
  std::vector<std::string> lines;
  for (const auto& slot : slots_) {
    if (!slot.active) continue;
    std::string line = slot.name + ": ";
    if (slot.messages == 0) {
      line += "waiting for " + slot.topic;
    } else {
      line += std::to_string(slot.scan.cloud->size()) + " points from " +
              std::to_string(slot.messages) + " message(s)" +
              (slot.cloud_done ? "" : ", accumulating");
    }
    if (slot.wants_imu && slot.acceleration_count == 0) line += ", waiting for " + slot.imu_topic;
    lines.push_back(line);
  }
  return lines;
}

std::vector<std::string> ScanCollector::missing() const {
  std::vector<std::string> names;
  for (const auto& slot : slots_) {
    if (!slot.done()) names.push_back(slot.name);
  }
  return names;
}

}  // namespace mrlr
