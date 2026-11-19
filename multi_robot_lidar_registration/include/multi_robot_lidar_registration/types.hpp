#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <functional>
#include <optional>
#include <string>

namespace mrlr {

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;
using CloudPtr = CloudT::Ptr;

/// Receives one line of progress output. Unset: nothing is logged.
using LogFn = std::function<void(const std::string&)>;

/// Oriented box around a robot body: `center + axes * (±hx, ±hy, ±hz)`.
struct OrientedBox {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();  ///< columns are the box axes
  Eigen::Vector3d half_extents = Eigen::Vector3d::Zero();

  /// The same box expressed in another frame, `T` mapping this frame into it.
  OrientedBox transformed(const Eigen::Matrix4d& T) const {
    OrientedBox out;
    out.center = T.block<3, 3>(0, 0) * center + T.block<3, 1>(0, 3);
    out.axes = T.block<3, 3>(0, 0) * axes;
    out.half_extents = half_extents;
    return out;
  }

  bool contains(const Eigen::Vector3d& p) const {
    const Eigen::Vector3d local = axes.transpose() * (p - center);
    return std::abs(local.x()) <= half_extents.x() && std::abs(local.y()) <= half_extents.y() &&
           std::abs(local.z()) <= half_extents.z();
  }
};

/// Angular and range limits of a LiDAR in its own sensor frame, in degrees and
/// metres. `azimuth_max < azimuth_min` describes a range that wraps at ±180°.
struct FieldOfView {
  double azimuth_min = -180.0;
  double azimuth_max = 180.0;
  double elevation_min = -90.0;
  double elevation_max = 90.0;
  double range_min = 0.0;
  double range_max = 1000.0;

  bool contains(const Eigen::Vector3d& p) const;
};

/// One robot as seen by the registration.
struct Robot {
  std::string name;
  /// Gravity-aligned scan (z up). All other members are given in this frame.
  CloudPtr cloud;
  /// Approximate box around the robot body.
  OrientedBox box;
  /// Pose of the LiDAR in the cloud frame. Only used by the mutual-observation check.
  Eigen::Isometry3d sensor_pose = Eigen::Isometry3d::Identity();
  /// Field of view of the LiDAR. Without it the mutual-observation check can
  /// confirm a pose but never reject one.
  std::optional<FieldOfView> fov;
};

}  // namespace mrlr
