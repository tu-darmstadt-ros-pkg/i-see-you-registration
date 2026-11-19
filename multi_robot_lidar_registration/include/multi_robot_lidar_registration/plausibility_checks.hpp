#pragma once

#include "multi_robot_lidar_registration/types.hpp"

namespace mrlr {

/// Outcome of a plausibility check. Only kRejected discards a registration;
/// everything else means the check could not disprove it.
enum class CheckOutcome {
  kNotRun,
  kPassed,
  kRejected,
  kOccluded,      ///< line of sight to the other robot is blocked
  kUndersampled,  ///< too few returns around the predicted position to tell
  kOutOfView,     ///< the other robot is outside the field of view
};

const char* to_string(CheckOutcome outcome);

// ── Bounding-box overlap ─────────────────────────────────────────────────────

/// Penetration depth of two boxes in metres; <= 0 if they are disjoint.
double box_penetration(const OrientedBox& a, const OrientedBox& b);

/// Rejects a registration that puts the two robot bodies into the same space.
/// `margin` is the penetration tolerated before the check rejects.
CheckOutcome check_box_overlap(const Robot& source, const Robot& target,
                               const Eigen::Matrix4d& T_target_source, double margin = 0.05);

// ── Mutual observation ───────────────────────────────────────────────────────

struct MutualObservationParams {
  double voxel_size = 0.05;        ///< occupancy voxel [m]
  int min_occupied_voxels = 3;     ///< occupied voxels in the box that count as "seen"
  double cone_half_angle_deg = 2.0;
  int min_cone_returns = 5;        ///< returns behind the box that prove the direction was scanned
  double near_field = 0.6;         ///< points closer to the sensor do not occlude [m]
  double self_voxel_size = 0.04;   ///< voxel for occlusion by the observer's own body [m]
  double target_clearance = 1.0;   ///< last part of the ray that is not tested for occlusion [m]
  double ground_crop = 0.1;        ///< cut from the bottom of the box to ignore ground returns [m]
};

/// Directional check (Algorithm 1 in the paper): does the scan of `observer`
/// agree with `target` standing at `T_observer_target`?
CheckOutcome check_observation(const Robot& observer, const Robot& target,
                               const Eigen::Matrix4d& T_observer_target,
                               const MutualObservationParams& params = {});

/// Runs the directional check both ways. A pair passes as soon as one robot
/// sees the other, and is rejected if neither does and at least one direction
/// rejects.
CheckOutcome check_mutual_observation(const Robot& source, const Robot& target,
                                      const Eigen::Matrix4d& T_target_source,
                                      const MutualObservationParams& params = {});

}  // namespace mrlr
