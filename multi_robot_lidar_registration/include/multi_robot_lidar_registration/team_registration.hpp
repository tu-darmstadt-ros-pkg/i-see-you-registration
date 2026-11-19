#pragma once

#include "multi_robot_lidar_registration/pairwise_matcher.hpp"
#include "multi_robot_lidar_registration/plausibility_checks.hpp"
#include "multi_robot_lidar_registration/types.hpp"

#include <vector>

namespace mrlr {

struct RegistrationParams {
  MatcherParams matcher;

  /// Penetration of two robot boxes tolerated by the bounding-box check [m].
  double box_overlap_margin = 0.05;

  /// The bounding-box check always runs. The mutual-observation check is
  /// optional because it relies on the sensor pose and field of view.
  bool mutual_observation_check = false;
  MutualObservationParams mutual_observation;

  /// A rejected pair is refined again from the pose composed along the
  /// spanning tree. The result is discarded if it moves further than this.
  double retry_max_translation = 2.0;   ///< [m]
  double retry_max_rotation_deg = 20.0;

  /// Pose-graph noise of an edge: `sigma * (1 + fitness_scale * gicp_fitness)`.
  double pose_graph_sigma = 0.05;
  double pose_graph_fitness_scale = 10.0;

  /// Run single-threaded so that the same input always gives the same result.
  bool deterministic = true;

  LogFn log;
};

/// Everything known about one robot pair, with `source < target` as indices
/// into the input.
struct PairReport {
  int source = 0;
  int target = 0;
  bool matched = false;  ///< the registration produced a transform
  Eigen::Matrix4d T_target_source = Eigen::Matrix4d::Identity();
  std::size_t num_inliers = 0;
  double gicp_fitness = 0.0;
  CheckOutcome box_check = CheckOutcome::kNotRun;
  CheckOutcome observation_check = CheckOutcome::kNotRun;
  bool accepted = false;  ///< matched and not rejected by a check
  bool in_tree = false;   ///< edge of the spanning tree
  bool retried = false;   ///< accepted only after the retry from the tree
};

struct TeamResult {
  /// Index of the robot whose frame is the common frame, -1 if no pair was accepted.
  int reference = -1;
  /// Per robot: whether it is connected to the reference, and its pose there.
  std::vector<bool> placed;
  std::vector<Eigen::Matrix4d> T_reference_robot;
  std::vector<PairReport> pairs;

  /// True if every robot is placed.
  bool success() const;
};

/// Registers a team of robots from one gravity-aligned scan per robot:
/// all-pairs registration, plausibility checks, maximum spanning tree, retry of
/// the rejected pairs, pose-graph optimisation.
TeamResult register_team(const std::vector<Robot>& robots, const RegistrationParams& params = {});

}  // namespace mrlr
