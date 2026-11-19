#pragma once

#include "multi_robot_lidar_registration/types.hpp"

namespace mrlr {

/// Copy of the cloud without NaN and infinite points.
CloudPtr remove_invalid_points(const CloudPtr& cloud);

/// Voxel-grid downsampling to the centroid of every voxel. The output order
/// does not depend on the input order.
CloudPtr voxel_downsample(const CloudPtr& cloud, double leaf_size);

CloudPtr transform_cloud(const CloudPtr& cloud, const Eigen::Matrix4f& T);

/// Rotation that turns a measured acceleration (pointing up when at rest) onto
/// +z. Only the direction of the vector matters.
Eigen::Matrix4d leveling_transform(const Eigen::Vector3d& acceleration);

/// Smallest field of view that contains all points of a scan given in the
/// sensor frame.
FieldOfView estimate_fov(const CloudPtr& cloud_in_sensor_frame);

}  // namespace mrlr
