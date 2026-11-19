#include "multi_robot_lidar_registration/config.hpp"

#include "multi_robot_lidar_registration/cloud_utils.hpp"

#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace mrlr {

namespace fs = std::filesystem;

namespace {

[[noreturn]] void fail(const std::string& message) { throw std::runtime_error(message); }

template <typename T>
void read(const YAML::Node& node, const char* key, T& value) {
  if (node[key]) value = node[key].as<T>();
}

Eigen::Vector3d read_vector(const YAML::Node& node, const std::string& what) {
  if (!node.IsSequence() || node.size() != 3) fail(what + " must be a list of three numbers");
  return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
}

std::pair<double, double> read_range(const YAML::Node& node, const std::string& what) {
  if (!node.IsSequence() || node.size() != 2) fail(what + " must be [min, max]");
  return {node[0].as<double>(), node[1].as<double>()};
}

Eigen::Matrix3d rotation_from_rpy(const Eigen::Vector3d& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

OrientedBox read_box(const YAML::Node& node, const std::string& robot) {
  const std::string what = "robots." + robot + ".bounding_box";
  if (!node || !node["size"]) fail(what + ".size is required");
  OrientedBox box;
  box.half_extents = 0.5 * read_vector(node["size"], what + ".size");
  if (node["center"]) box.center = read_vector(node["center"], what + ".center");
  if (node["rpy"]) box.axes = rotation_from_rpy(read_vector(node["rpy"], what + ".rpy"));
  return box;
}

FieldOfView read_fov(const YAML::Node& node, const std::string& robot) {
  const std::string what = "robots." + robot + ".fov";
  FieldOfView fov;
  if (node["azimuth"]) {
    std::tie(fov.azimuth_min, fov.azimuth_max) = read_range(node["azimuth"], what + ".azimuth");
  }
  if (node["elevation"]) {
    std::tie(fov.elevation_min, fov.elevation_max) =
        read_range(node["elevation"], what + ".elevation");
  }
  if (node["range"]) {
    std::tie(fov.range_min, fov.range_max) = read_range(node["range"], what + ".range");
  }
  return fov;
}

RobotConfig read_robot(const std::string& name, const YAML::Node& node, const fs::path& base_dir) {
  RobotConfig robot;
  robot.name = name;
  read(node, "pcd", robot.pcd);
  read(node, "topic", robot.topic);
  if (robot.pcd.empty() == robot.topic.empty()) {
    fail("robots." + name + " needs either 'pcd' or 'topic'");
  }
  if (!robot.pcd.empty() && fs::path(robot.pcd).is_relative()) {
    robot.pcd = (base_dir / robot.pcd).string();
  }
  read(node, "accumulate", robot.accumulate);
  read(node, "imu_topic", robot.imu_topic);
  read(node, "frame_id", robot.frame_id);
  if (node["gravity"]) robot.gravity = read_vector(node["gravity"], "robots." + name + ".gravity");

  robot.box = read_box(node["bounding_box"], name);
  if (const auto pose = node["sensor_pose"]) {
    if (pose["xyz"]) {
      robot.sensor_pose.translation() = read_vector(pose["xyz"], "robots." + name + ".sensor_pose.xyz");
    }
    if (pose["rpy"]) {
      robot.sensor_pose.linear() =
          rotation_from_rpy(read_vector(pose["rpy"], "robots." + name + ".sensor_pose.rpy"));
    }
  }
  if (node["fov"]) robot.fov = read_fov(node["fov"], name);
  return robot;
}

// ── Dataset snapshots ────────────────────────────────────────────────────────
//
//   <snapshot>/<robot>/cloud_1.pcd       scan in the LiDAR frame
//                      cloud_1.gravity   "ax ay az", acceleration at rest
//                      ego_obb.txt       box around the robot body
//                      metadata.yaml     field of view covered by the scan

OrientedBox read_box_file(const fs::path& path) {
  std::ifstream file(path);
  if (!file) fail("cannot open " + path.string());

  OrientedBox box;
  int found = 0;
  for (std::string line; std::getline(file, line);) {
    const auto colon = line.find(':');
    if (line.empty() || line[0] == '#' || colon == std::string::npos) continue;
    const std::string key = line.substr(0, colon);
    std::istringstream values(line.substr(colon + 1));
    if (key == "center" && values >> box.center.x() >> box.center.y() >> box.center.z()) {
      ++found;
    } else if (key == "half_extents" &&
               values >> box.half_extents.x() >> box.half_extents.y() >> box.half_extents.z()) {
      ++found;
    } else if (double w, x, y, z; key == "quaternion_wxyz" && values >> w >> x >> y >> z) {
      box.axes = Eigen::Quaterniond(w, x, y, z).normalized().toRotationMatrix();
      ++found;
    }
  }
  if (found != 3) fail(path.string() + " needs center, quaternion_wxyz and half_extents");
  return box;
}

std::optional<FieldOfView> read_metadata_fov(const fs::path& path, const std::string& cloud) {
  if (!fs::exists(path)) return std::nullopt;
  const YAML::Node node = YAML::LoadFile(path.string())["clouds"][cloud]["actual_fov"];
  if (!node || !node.IsMap()) return std::nullopt;
  FieldOfView fov;
  read(node, "azimuth_min_deg", fov.azimuth_min);
  read(node, "azimuth_max_deg", fov.azimuth_max);
  read(node, "elevation_min_deg", fov.elevation_min);
  read(node, "elevation_max_deg", fov.elevation_max);
  // Scans of spinning LiDARs name the elevation limits differently.
  read(node, "vertical_min_deg", fov.elevation_min);
  read(node, "vertical_max_deg", fov.elevation_max);
  read(node, "range_min_m", fov.range_min);
  read(node, "range_max_m", fov.range_max);
  return fov;
}

std::vector<RobotConfig> read_snapshot(const fs::path& dir) {
  if (!fs::is_directory(dir)) fail("snapshot directory not found: " + dir.string());
  std::vector<RobotConfig> robots;
  for (const auto& entry : fs::directory_iterator(dir)) {
    const fs::path pcd = entry.path() / "cloud_1.pcd";
    if (!entry.is_directory() || !fs::exists(pcd)) continue;
    RobotConfig robot;
    robot.name = entry.path().filename().string();
    robot.frame_id = robot.name;
    robot.pcd = pcd.string();
    robot.box = read_box_file(entry.path() / "ego_obb.txt");
    robot.fov = read_metadata_fov(entry.path() / "metadata.yaml", "cloud_1");
    robots.push_back(robot);
  }
  std::sort(robots.begin(), robots.end(),
            [](const RobotConfig& a, const RobotConfig& b) { return a.name < b.name; });
  return robots;
}

void read_registration(const YAML::Node& node, RegistrationParams& params) {
  if (!node) return;
  read(node, "noise_bound", params.matcher.noise_bound);
  read(node, "min_inliers", params.matcher.min_inliers);
  read(node, "max_attempts", params.matcher.max_attempts);
  read(node, "gicp_voxel_size", params.matcher.gicp_voxel_size);
  read(node, "gicp_max_correspondence_distance", params.matcher.gicp_max_correspondence_distance);
  read(node, "box_overlap_margin", params.box_overlap_margin);
  read(node, "deterministic", params.deterministic);
  if (const auto obs = node["mutual_observation"]) {
    read(obs, "voxel_size", params.mutual_observation.voxel_size);
    read(obs, "min_occupied_voxels", params.mutual_observation.min_occupied_voxels);
    read(obs, "cone_half_angle_deg", params.mutual_observation.cone_half_angle_deg);
    read(obs, "min_cone_returns", params.mutual_observation.min_cone_returns);
  }
}

}  // namespace

Config load_config(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    fail("cannot read config file " + path + ": " + e.what());
  }
  const fs::path base_dir = fs::absolute(path).parent_path();

  Config config;
  try {
    if (root["snapshot"]) {
      fs::path dir = root["snapshot"].as<std::string>();
      if (dir.is_relative()) dir = base_dir / dir;
      config.robots = read_snapshot(dir);
    }
    for (const auto& entry : root["robots"]) {
      config.robots.push_back(read_robot(entry.first.as<std::string>(), entry.second, base_dir));
    }
    read(root, "reference", config.reference);
    read(root, "timeout", config.timeout);
    read(root, "mutual_observation_check", config.registration.mutual_observation_check);
    read_registration(root["registration"], config.registration);
  } catch (const YAML::Exception& e) {
    fail("invalid config file " + path + ": " + e.what());
  }

  if (config.robots.size() < 2) fail("config file " + path + " lists fewer than two robots");
  for (std::size_t i = 0; i < config.robots.size(); ++i) {
    for (std::size_t j = i + 1; j < config.robots.size(); ++j) {
      if (config.robots[i].name == config.robots[j].name) {
        fail("robot '" + config.robots[i].name + "' is configured twice");
      }
    }
  }
  if (!config.reference.empty() &&
      std::none_of(config.robots.begin(), config.robots.end(),
                   [&](const RobotConfig& r) { return r.name == config.reference; })) {
    fail("reference '" + config.reference + "' is not one of the robots");
  }
  return config;
}

RawScan load_pcd_scan(const RobotConfig& robot) {
  RawScan scan;
  scan.cloud = std::make_shared<CloudT>();
  if (pcl::io::loadPCDFile<PointT>(robot.pcd, *scan.cloud) < 0) {
    fail("cannot read " + robot.pcd);
  }
  scan.gravity = robot.gravity;
  if (!scan.gravity) {
    std::ifstream file(fs::path(robot.pcd).replace_extension(".gravity"));
    Eigen::Vector3d g;
    if (file && file >> g.x() >> g.y() >> g.z()) scan.gravity = g;
  }
  return scan;
}

PreparedRobot prepare_robot(const RobotConfig& config, const RawScan& scan,
                            bool estimate_missing_fov) {
  const CloudPtr cloud = remove_invalid_points(scan.cloud);
  if (cloud->empty()) fail("the scan of '" + config.name + "' is empty");

  PreparedRobot out;
  if (scan.gravity) out.T_level_input = leveling_transform(*scan.gravity);
  const Eigen::Matrix4d& T = out.T_level_input;

  Robot& robot = out.robot;
  robot.name = config.name;
  robot.cloud = scan.gravity ? transform_cloud(cloud, T.cast<float>()) : cloud;
  robot.box = config.box.transformed(T);
  robot.sensor_pose = Eigen::Isometry3d(T) * config.sensor_pose;
  robot.fov = config.fov;
  if (!robot.fov && estimate_missing_fov) {
    robot.fov = estimate_fov(
        transform_cloud(cloud, config.sensor_pose.inverse().matrix().cast<float>()));
  }
  return out;
}

}  // namespace mrlr
