#pragma once

#include "multi_robot_lidar_registration/types.hpp"

#include <vector>

namespace mrlr {

struct MatcherParams {
  /// Start the coarse-to-fine search at a voxel size derived from the clouds
  /// and halve it after every failed attempt. Off: one attempt at `voxel_size`.
  bool auto_voxel = true;
  double voxel_size = 0.1;   ///< [m]
  int max_attempts = 3;      ///< only with auto_voxel
  double noise_bound = 0.3;  ///< KISS-Matcher inlier threshold [m]
  int max_correspondences = 5000;
  /// A global registration with fewer inliers is discarded.
  int min_inliers = 7;

  bool gicp = true;
  double gicp_voxel_size = 0.2;                   ///< [m]
  int gicp_max_iterations = 64;
  double gicp_max_correspondence_distance = 1.0;  ///< [m]
};

/// A scan prepared once for all the pairs it takes part in.
struct MatchCloud {
  std::vector<Eigen::Vector3f> points;  ///< finite points of the scan
  CloudPtr gicp_cloud;                  ///< scan downsampled for GICP
  double auto_voxel = 0.0;              ///< voxel size that keeps about 9000 points
};

struct PairwiseResult {
  bool valid = false;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();  ///< T_target_source
  std::size_t num_inliers = 0;  ///< inliers of the global registration
  bool gicp_converged = false;
  double gicp_fitness = 0.0;    ///< mean squared correspondence distance [m²]
};

/// Global registration with KISS-Matcher, refined with GICP.
class PairwiseMatcher {
 public:
  explicit PairwiseMatcher(const MatcherParams& params = {}) : params_(params) {}

  MatchCloud prepare(const CloudPtr& cloud) const;

  /// Registers `source` to `target` without an initial guess.
  PairwiseResult match(const MatchCloud& source, const MatchCloud& target) const;

  /// GICP only, started at `T_target_source`.
  PairwiseResult refine(const MatchCloud& source, const MatchCloud& target,
                        const Eigen::Matrix4d& T_target_source) const;

 private:
  MatcherParams params_;
};

}  // namespace mrlr
