#include "multi_robot_lidar_registration/plausibility_checks.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace mrlr {

const char* to_string(CheckOutcome outcome) {
  switch (outcome) {
    case CheckOutcome::kNotRun:       return "not run";
    case CheckOutcome::kPassed:       return "passed";
    case CheckOutcome::kRejected:     return "rejected";
    case CheckOutcome::kOccluded:     return "occluded";
    case CheckOutcome::kUndersampled: return "undersampled";
    case CheckOutcome::kOutOfView:    return "out of view";
  }
  return "unknown";
}

// ── Bounding-box overlap ─────────────────────────────────────────────────────

double box_penetration(const OrientedBox& a, const OrientedBox& b) {
  // Separating axis theorem for two oriented boxes: 3 + 3 face normals and the
  // 9 cross products of their edges. The smallest overlap over all axes is the
  // penetration depth.
  const Eigen::Vector3d d = b.center - a.center;
  const auto overlap_on = [&](const Eigen::Vector3d& axis) {
    double ra = 0.0, rb = 0.0;
    for (int i = 0; i < 3; ++i) {
      ra += a.half_extents[i] * std::abs(a.axes.col(i).dot(axis));
      rb += b.half_extents[i] * std::abs(b.axes.col(i).dot(axis));
    }
    return ra + rb - std::abs(d.dot(axis));
  };

  double min_overlap = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 3; ++i) {
    for (const Eigen::Vector3d axis : {a.axes.col(i).eval(), b.axes.col(i).eval()}) {
      const double overlap = overlap_on(axis);
      if (overlap <= 0.0) return overlap;
      min_overlap = std::min(min_overlap, overlap);
    }
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      Eigen::Vector3d axis = a.axes.col(i).cross(b.axes.col(j));
      if (axis.norm() < 1e-6) continue;  // parallel edges
      axis.normalize();
      const double overlap = overlap_on(axis);
      if (overlap <= 0.0) return overlap;
      min_overlap = std::min(min_overlap, overlap);
    }
  }
  return min_overlap;
}

CheckOutcome check_box_overlap(const Robot& source, const Robot& target,
                               const Eigen::Matrix4d& T_target_source, double margin) {
  const double depth = box_penetration(source.box.transformed(T_target_source), target.box);
  return depth > margin ? CheckOutcome::kRejected : CheckOutcome::kPassed;
}

// ── Mutual observation ───────────────────────────────────────────────────────

namespace {

struct VoxelHash {
  std::size_t operator()(const Eigen::Vector3i& v) const {
    std::size_t seed = 0;
    for (int i = 0; i < 3; ++i) {
      seed ^= std::hash<int>()(v[i]) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    }
    return seed;
  }
};
using VoxelSet = std::unordered_set<Eigen::Vector3i, VoxelHash>;

Eigen::Vector3i voxel_of(const Eigen::Vector3d& p, double voxel_size) {
  return (p / voxel_size).array().floor().cast<int>();
}

/// True if the ray from the origin to `target` passes through an occupied
/// voxel between `min_distance` and `target_clearance` before the target.
bool ray_blocked(const Eigen::Vector3d& target, const VoxelSet& occupied, double voxel_size,
                 double min_distance, double target_clearance) {
  const double distance = target.norm();
  const double max_distance = distance - target_clearance;
  if (distance < 1e-6 || max_distance <= 0.0) return false;
  const Eigen::Vector3d dir = target / distance;

  // Voxel traversal (Amanatides & Woo). `t_next[i]` is the ray length at which
  // the next voxel boundary along axis i is crossed.
  const double inf = std::numeric_limits<double>::infinity();
  Eigen::Vector3i voxel = Eigen::Vector3i::Zero();
  Eigen::Vector3i step;
  Eigen::Vector3d t_next, t_delta;
  for (int i = 0; i < 3; ++i) {
    step[i] = dir[i] > 0.0 ? 1 : (dir[i] < 0.0 ? -1 : 0);
    const bool moves = step[i] != 0 && std::abs(dir[i]) >= 1e-12;
    t_next[i] = moves ? (step[i] > 0 ? voxel_size : 0.0) / dir[i] : inf;
    t_delta[i] = moves ? voxel_size / std::abs(dir[i]) : inf;
  }

  for (double t = 0.0; t <= max_distance;) {
    if (t >= min_distance && occupied.count(voxel)) return true;
    t = t_next.minCoeff();
    // Step along every axis whose boundary is reached, so that a ray through
    // an edge or corner does not skip the voxels touching it.
    for (int i = 0; i < 3; ++i) {
      if (t_next[i] <= t + 1e-9) {
        voxel[i] += step[i];
        t_next[i] += t_delta[i];
      }
    }
  }
  return false;
}

/// The box without its lowest `crop` metres.
OrientedBox crop_bottom(const OrientedBox& box, double crop) {
  crop = std::clamp(crop, 0.0, 2.0 * box.half_extents.z());
  OrientedBox out = box;
  out.center += box.axes.col(2) * (0.5 * crop);
  out.half_extents.z() = std::max(0.0, box.half_extents.z() - 0.5 * crop);
  return out;
}

Eigen::Vector3d to_vector(const PointT& p) { return {p.x, p.y, p.z}; }

}  // namespace

CheckOutcome check_observation(const Robot& observer, const Robot& target,
                               const Eigen::Matrix4d& T_observer_target,
                               const MutualObservationParams& params) {
  const CloudT& cloud = *observer.cloud;
  const OrientedBox target_box = target.box.transformed(T_observer_target);
  const OrientedBox search_box = crop_bottom(target_box, params.ground_crop);

  const auto count_occupied_voxels_in_box = [&] {
    VoxelSet occupied;
    for (const auto& point : cloud.points) {
      const Eigen::Vector3d p = to_vector(point);
      if (search_box.contains(p)) occupied.insert(voxel_of(p, params.voxel_size));
    }
    return static_cast<int>(occupied.size());
  };

  // Without a field of view, finding the robot still confirms the pose, but
  // not finding it means nothing.
  if (!observer.fov) {
    return count_occupied_voxels_in_box() >= params.min_occupied_voxels
               ? CheckOutcome::kPassed
               : CheckOutcome::kUndersampled;
  }

  if (!observer.fov->contains(observer.sensor_pose.inverse() * target_box.center)) {
    return CheckOutcome::kOutOfView;
  }

  // Everything below is relative to the sensor position.
  const Eigen::Vector3d origin = observer.sensor_pose.translation();
  const Eigen::Vector3d ray = target_box.center - origin;

  // Occlusion by the observer's own body, which sits inside the near field.
  VoxelSet own_body;
  for (const auto& point : cloud.points) {
    const Eigen::Vector3d p = to_vector(point);
    if (observer.box.contains(p)) own_body.insert(voxel_of(p - origin, params.self_voxel_size));
  }
  if (ray_blocked(ray, own_body, params.self_voxel_size, 0.05, 0.0)) {
    return CheckOutcome::kOccluded;
  }

  // Occlusion by the environment.
  VoxelSet scene;
  for (const auto& point : cloud.points) {
    const Eigen::Vector3d p = to_vector(point) - origin;
    if (p.squaredNorm() >= params.near_field * params.near_field) {
      scene.insert(voxel_of(p, params.voxel_size));
    }
  }
  if (ray_blocked(ray, scene, params.voxel_size, 0.0, params.target_clearance)) {
    return CheckOutcome::kOccluded;
  }

  if (count_occupied_voxels_in_box() >= params.min_occupied_voxels) return CheckOutcome::kPassed;

  // The box is empty. That only disproves the pose if the sensor has scanned
  // this direction: count the returns in a narrow cone at or behind the box.
  const double range = ray.norm();
  const double min_range = std::max(range, params.near_field);
  const double cos_cone = std::cos(params.cone_half_angle_deg * M_PI / 180.0);
  int cone_returns = 0;
  for (const auto& point : cloud.points) {
    const Eigen::Vector3d p = to_vector(point) - origin;
    const double r = p.norm();
    if (r >= min_range && p.dot(ray) / (r * range) >= cos_cone) ++cone_returns;
  }
  return cone_returns >= params.min_cone_returns ? CheckOutcome::kRejected
                                                 : CheckOutcome::kUndersampled;
}

CheckOutcome check_mutual_observation(const Robot& source, const Robot& target,
                                      const Eigen::Matrix4d& T_target_source,
                                      const MutualObservationParams& params) {
  const CheckOutcome forward =
      check_observation(source, target, T_target_source.inverse(), params);
  const CheckOutcome backward = check_observation(target, source, T_target_source, params);

  // One robot seeing the other confirms the pose. Otherwise a rejection
  // outweighs the outcomes that carry no information.
  //
  // Note: this differs slightly from the description in the paper. A
  // detection in one direction takes precedence over a rejection in the other.
  for (const CheckOutcome outcome :
       {CheckOutcome::kPassed, CheckOutcome::kRejected, CheckOutcome::kOccluded,
        CheckOutcome::kUndersampled}) {
    if (forward == outcome || backward == outcome) return outcome;
  }
  return CheckOutcome::kOutOfView;
}

}  // namespace mrlr
