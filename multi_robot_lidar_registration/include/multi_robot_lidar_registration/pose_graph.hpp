#pragma once

#include <Eigen/Core>

#include <vector>

namespace mrlr {

/// Relative pose measurement between two nodes of the pose graph.
struct PoseGraphEdge {
  int from = 0;
  int to = 0;
  Eigen::Matrix4d T_from_to = Eigen::Matrix4d::Identity();
  double sigma = 0.05;  ///< isotropic standard deviation [m, rad]
};

/// Optimises the poses with Levenberg-Marquardt and a Huber kernel on every
/// edge. `initial[i]` is the pose of node i in the frame of node `root`, which
/// stays fixed. Returns the optimised poses, or `initial` if the solver fails.
std::vector<Eigen::Matrix4d> optimize_pose_graph(const std::vector<Eigen::Matrix4d>& initial,
                                                 int root, const std::vector<PoseGraphEdge>& edges);

}  // namespace mrlr
