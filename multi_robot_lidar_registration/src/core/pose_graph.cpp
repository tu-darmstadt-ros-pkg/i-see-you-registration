#include "multi_robot_lidar_registration/pose_graph.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <exception>

namespace mrlr {

using gtsam::symbol_shorthand::X;

std::vector<Eigen::Matrix4d> optimize_pose_graph(const std::vector<Eigen::Matrix4d>& initial,
                                                 int root,
                                                 const std::vector<PoseGraphEdge>& edges) {
  const auto to_pose = [](const Eigen::Matrix4d& T) {
    return gtsam::Pose3(gtsam::Rot3(T.block<3, 3>(0, 0)), gtsam::Point3(T.block<3, 1>(0, 3)));
  };

  gtsam::NonlinearFactorGraph graph;
  graph.addPrior(X(root), gtsam::Pose3(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
  for (const auto& edge : edges) {
    const auto noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(1.345),
        gtsam::noiseModel::Isotropic::Sigma(6, edge.sigma));
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(edge.from), X(edge.to),
                                                            to_pose(edge.T_from_to), noise);
  }

  gtsam::Values values;
  for (std::size_t i = 0; i < initial.size(); ++i) values.insert(X(i), to_pose(initial[i]));

  gtsam::LevenbergMarquardtParams lm_params;
  lm_params.maxIterations = 100;
  lm_params.setVerbosity("SILENT");
  try {
    values = gtsam::LevenbergMarquardtOptimizer(graph, values, lm_params).optimize();
  } catch (const std::exception&) {
    return initial;
  }

  // Express the result in the frame of the root, which the prior holds only
  // approximately at the origin.
  const gtsam::Pose3 root_pose = values.at<gtsam::Pose3>(X(root));
  std::vector<Eigen::Matrix4d> optimized(initial.size());
  for (std::size_t i = 0; i < initial.size(); ++i) {
    optimized[i] = root_pose.between(values.at<gtsam::Pose3>(X(i))).matrix();
  }
  return optimized;
}

}  // namespace mrlr
