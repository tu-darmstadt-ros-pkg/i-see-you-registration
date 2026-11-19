#include "multi_robot_lidar_registration/cloud_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>

namespace mrlr {

bool FieldOfView::contains(const Eigen::Vector3d& p) const {
  const double range = p.norm();
  if (range < 1e-6) return false;
  const double azimuth = std::atan2(p.y(), p.x()) * 180.0 / M_PI;
  const double elevation = std::asin(p.z() / range) * 180.0 / M_PI;

  const bool azimuth_ok = azimuth_max < azimuth_min
                              ? (azimuth >= azimuth_min || azimuth <= azimuth_max)
                              : (azimuth >= azimuth_min && azimuth <= azimuth_max);
  return azimuth_ok && elevation >= elevation_min && elevation <= elevation_max &&
         range >= range_min && range <= range_max;
}

CloudPtr remove_invalid_points(const CloudPtr& cloud) {
  auto out = std::make_shared<CloudT>();
  if (!cloud) return out;
  out->reserve(cloud->size());
  for (const auto& p : cloud->points) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) out->push_back(p);
  }
  return out;
}

CloudPtr voxel_downsample(const CloudPtr& cloud, double leaf_size) {
  if (!cloud || cloud->empty() || leaf_size <= 0.0) return cloud;

  struct Sum {
    double x = 0.0, y = 0.0, z = 0.0;
    std::size_t count = 0;
  };
  // Ordered map: the output order follows the voxel index, not the input.
  std::map<std::tuple<std::int64_t, std::int64_t, std::int64_t>, Sum> voxels;
  const double inv_leaf = 1.0 / leaf_size;
  for (const auto& p : cloud->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    auto& sum = voxels[{static_cast<std::int64_t>(std::floor(p.x * inv_leaf)),
                        static_cast<std::int64_t>(std::floor(p.y * inv_leaf)),
                        static_cast<std::int64_t>(std::floor(p.z * inv_leaf))}];
    sum.x += p.x;
    sum.y += p.y;
    sum.z += p.z;
    ++sum.count;
  }

  auto out = std::make_shared<CloudT>();
  out->reserve(voxels.size());
  for (const auto& [key, sum] : voxels) {
    const double inv_count = 1.0 / static_cast<double>(sum.count);
    out->emplace_back(static_cast<float>(sum.x * inv_count), static_cast<float>(sum.y * inv_count),
                      static_cast<float>(sum.z * inv_count));
  }
  return out;
}

CloudPtr transform_cloud(const CloudPtr& cloud, const Eigen::Matrix4f& T) {
  auto out = std::make_shared<CloudT>();
  if (!cloud) return out;
  out->reserve(cloud->size());
  for (const auto& p : cloud->points) {
    const Eigen::Vector4f q = T * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
    out->emplace_back(q.x(), q.y(), q.z());
  }
  return out;
}

Eigen::Matrix4d leveling_transform(const Eigen::Vector3d& acceleration) {
  if (acceleration.norm() < 1e-6) return Eigen::Matrix4d::Identity();
  const Eigen::Quaterniond q =
      Eigen::Quaterniond::FromTwoVectors(acceleration.normalized(), Eigen::Vector3d::UnitZ());
  // Rounded to single precision, the precision of the points it is applied to.
  return Eigen::Affine3f(q.cast<float>()).matrix().cast<double>();
}

FieldOfView estimate_fov(const CloudPtr& cloud) {
  FieldOfView fov;
  if (!cloud || cloud->empty()) return fov;
  fov = {180.0, -180.0, 90.0, -90.0, 1e9, 0.0};
  for (const auto& p : cloud->points) {
    const double range = std::sqrt(double(p.x) * p.x + double(p.y) * p.y + double(p.z) * p.z);
    if (!std::isfinite(range) || range < 1e-6) continue;
    const double azimuth = std::atan2(p.y, p.x) * 180.0 / M_PI;
    const double elevation = std::asin(p.z / range) * 180.0 / M_PI;
    fov.azimuth_min = std::min(fov.azimuth_min, azimuth);
    fov.azimuth_max = std::max(fov.azimuth_max, azimuth);
    fov.elevation_min = std::min(fov.elevation_min, elevation);
    fov.elevation_max = std::max(fov.elevation_max, elevation);
    fov.range_min = std::min(fov.range_min, range);
    fov.range_max = std::max(fov.range_max, range);
  }
  return fov;
}

}  // namespace mrlr
