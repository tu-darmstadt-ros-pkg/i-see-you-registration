#pragma once

#include "multi_robot_lidar_registration/team_registration.hpp"
#include "multi_robot_lidar_registration/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace mrlr {

/// Where the scan of one robot comes from and what is known about the robot.
struct RobotConfig {
  std::string name;

  // Scan source: exactly one of the two.
  std::string pcd;    ///< path of a PCD file
  std::string topic;  ///< sensor_msgs/PointCloud2 topic
  double accumulate = 1.0;  ///< seconds of messages to merge; 0 takes a single message

  // Gravity. Without either, the scan is taken to be gravity-aligned already.
  std::optional<Eigen::Vector3d> gravity;  ///< acceleration at rest in the scan frame
  std::string imu_topic;                   ///< sensor_msgs/Imu topic, averaged while accumulating

  /// TF frame of the scan. Topic sources default to the frame of the messages.
  std::string frame_id;

  // Given in the frame of the scan as it arrives, i.e. before gravity alignment.
  OrientedBox box;
  Eigen::Isometry3d sensor_pose = Eigen::Isometry3d::Identity();
  std::optional<FieldOfView> fov;
};

struct Config {
  std::vector<RobotConfig> robots;
  /// Name of the robot whose frame becomes the parent of all others. Empty:
  /// chosen by the registration.
  std::string reference;
  /// Seconds to wait for the scans of all robots.
  double timeout = 30.0;
  RegistrationParams registration;
};

/// Reads a configuration file. Throws std::runtime_error with a message that
/// names the offending entry.
Config load_config(const std::string& path);

/// A scan as it arrived, before gravity alignment.
struct RawScan {
  CloudPtr cloud;
  std::optional<Eigen::Vector3d> gravity;
};

/// Loads the PCD file of a robot. Uses the configured gravity vector, else the
/// sidecar file `<name>.gravity` next to the PCD if there is one.
RawScan load_pcd_scan(const RobotConfig& robot);

/// A robot ready for registration, and how its frame relates to the input.
struct PreparedRobot {
  Robot robot;
  /// Rotation from the input frame of the scan into the gravity-aligned frame
  /// the registration works in. Identity if the scan arrived aligned.
  Eigen::Matrix4d T_level_input = Eigen::Matrix4d::Identity();
};

/// Aligns a scan with gravity and expresses box, sensor pose and field of view
/// in the aligned frame. With `estimate_missing_fov`, a robot without a
/// configured field of view gets the one covered by its scan.
PreparedRobot prepare_robot(const RobotConfig& config, const RawScan& scan,
                            bool estimate_missing_fov);

}  // namespace mrlr
