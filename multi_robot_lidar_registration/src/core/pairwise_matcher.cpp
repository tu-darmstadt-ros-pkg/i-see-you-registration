#include "multi_robot_lidar_registration/pairwise_matcher.hpp"

#include "multi_robot_lidar_registration/cloud_utils.hpp"

#include <kiss_matcher/KISSMatcher.hpp>
#include <pcl/filters/voxel_grid.h>
#include <small_gicp/pcl/pcl_point.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>

namespace mrlr {

namespace {

/// Number of points KISS-Matcher should work on after voxel sampling.
constexpr std::size_t kPointBudget = 9000;

std::uint64_t voxel_key(const Eigen::Vector3f& p, double inv_voxel) {
  // Three 21-bit signed cell indices packed into one key.
  const auto cell = [inv_voxel](float v) {
    return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v * inv_voxel)) +
                                      (1 << 20));
  };
  return (cell(p.x()) << 42) | (cell(p.y()) << 21) | cell(p.z());
}

std::size_t count_occupied_voxels(const std::vector<Eigen::Vector3f>& points, double voxel) {
  std::unordered_set<std::uint64_t> cells;
  cells.reserve(points.size() / 4);
  for (const auto& p : points) cells.insert(voxel_key(p, 1.0 / voxel));
  return cells.size();
}

/// Coarsest voxel size at which the cloud still keeps `budget` points.
double voxel_for_budget(const std::vector<Eigen::Vector3f>& points, std::size_t budget) {
  double lo = 0.05, hi = 1.6;
  if (count_occupied_voxels(points, hi) >= budget) return hi;
  if (count_occupied_voxels(points, lo) <= budget) return lo;
  for (int i = 0; i < 8; ++i) {
    const double mid = 0.5 * (lo + hi);
    (count_occupied_voxels(points, mid) >= budget ? lo : hi) = mid;
  }
  return lo;
}

/// Voxel sampling to centroids, sorted by voxel. KISS-Matcher's own sampling
/// runs in parallel and returns the points in a varying order.
std::vector<Eigen::Vector3f> voxel_sample(const std::vector<Eigen::Vector3f>& points,
                                          double voxel) {
  std::vector<std::pair<std::uint64_t, Eigen::Vector3f>> keyed;
  keyed.reserve(points.size());
  for (const auto& p : points) keyed.emplace_back(voxel_key(p, 1.0 / voxel), p);
  std::sort(keyed.begin(), keyed.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  std::vector<Eigen::Vector3f> out;
  for (std::size_t i = 0; i < keyed.size();) {
    const std::uint64_t key = keyed[i].first;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::size_t count = 0;
    for (; i < keyed.size() && keyed[i].first == key; ++i, ++count) {
      sum += keyed[i].second.cast<double>();
    }
    out.push_back((sum / static_cast<double>(count)).cast<float>());
  }
  return out;
}

std::vector<Eigen::Vector3f> to_points(const CloudPtr& cloud) {
  std::vector<Eigen::Vector3f> points;
  points.reserve(cloud->size());
  for (const auto& p : cloud->points) {
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      points.emplace_back(p.x, p.y, p.z);
    }
  }
  return points;
}

/// Runs GICP from `seed` and stores the outcome in `result`.
void run_gicp(const MatcherParams& params, const MatchCloud& source, const MatchCloud& target,
              const Eigen::Matrix4d& seed, PairwiseResult& result) {
  small_gicp::RegistrationPCL<PointT, PointT> gicp;
  gicp.setNumThreads(1);
  gicp.setCorrespondenceRandomness(20);
  gicp.setMaximumIterations(params.gicp_max_iterations);
  // Translation tolerance in metres. Much smaller values rarely converge on
  // large planar scenes.
  gicp.setTransformationEpsilon(1e-4);
  gicp.setMaxCorrespondenceDistance(params.gicp_max_correspondence_distance);
  gicp.setInputSource(source.gicp_cloud);
  gicp.setInputTarget(target.gicp_cloud);

  CloudT aligned;
  gicp.align(aligned, seed.cast<float>());
  result.gicp_converged = gicp.hasConverged();
  result.gicp_fitness = gicp.getFitnessScore();
  if (result.gicp_converged) result.transform = gicp.getFinalTransformation().cast<double>();
}

bool has_gicp_clouds(const MatchCloud& a, const MatchCloud& b) {
  return a.gicp_cloud && b.gicp_cloud && !a.gicp_cloud->empty() && !b.gicp_cloud->empty();
}

}  // namespace

MatchCloud PairwiseMatcher::prepare(const CloudPtr& cloud) const {
  MatchCloud out;
  if (!cloud || cloud->empty()) return out;
  out.points = to_points(cloud);

  const auto coarse = voxel_downsample(cloud, params_.voxel_size);
  out.auto_voxel = voxel_for_budget(to_points(coarse), kPointBudget);

  out.gicp_cloud = cloud;
  if (params_.gicp_voxel_size > 0.0) {
    pcl::VoxelGrid<PointT> grid;
    grid.setInputCloud(cloud);
    const auto leaf = static_cast<float>(params_.gicp_voxel_size);
    grid.setLeafSize(leaf, leaf, leaf);
    out.gicp_cloud = std::make_shared<CloudT>();
    grid.filter(*out.gicp_cloud);
  }
  return out;
}

PairwiseResult PairwiseMatcher::match(const MatchCloud& source, const MatchCloud& target) const {
  if (source.points.empty() || target.points.empty()) return {};

  // Start coarse, where descriptors are cheap and distinctive, and halve the
  // voxel size whenever the registration fails.
  const double start_voxel =
      params_.auto_voxel ? std::clamp(std::max(source.auto_voxel, target.auto_voxel), 0.1, 1.0)
                         : params_.voxel_size;
  const int attempts = params_.auto_voxel ? std::max(1, params_.max_attempts) : 1;

  for (int attempt = 0; attempt < attempts; ++attempt) {
    const double voxel = start_voxel / static_cast<double>(1 << attempt);
    // The inlier threshold cannot be finer than the sampling.
    const double noise_bound =
        params_.auto_voxel ? std::max(params_.noise_bound, voxel) : params_.noise_bound;

    const kiss_matcher::KISSMatcherConfig config(
        static_cast<float>(voxel),
        /*use_voxel_sampling=*/false,
        /*use_quatro=*/true,  // the clouds are gravity-aligned: solve for yaw only
        /*thr_linearity=*/1.0f,
        params_.max_correspondences,
        /*normal_r_gain=*/3.0f,
        /*fpfh_r_gain=*/5.0f,
        /*robin_noise_bound_gain=*/static_cast<float>(noise_bound / voxel),
        /*solver_noise_bound_gain=*/static_cast<float>(noise_bound * 0.75 / voxel));
    kiss_matcher::KISSMatcher matcher(config);
    const auto solution =
        matcher.estimate(voxel_sample(source.points, voxel), voxel_sample(target.points, voxel));
    if (!solution.valid) continue;

    PairwiseResult result;
    result.valid = true;
    result.transform.block<3, 3>(0, 0) = solution.rotation.cast<double>();
    result.transform.block<3, 1>(0, 3) = solution.translation.cast<double>();
    result.num_inliers = matcher.getNumFinalInliers();

    if (params_.min_inliers > 0 && static_cast<int>(result.num_inliers) < params_.min_inliers) {
      result.valid = false;
      if (attempt + 1 < attempts) continue;
      return result;
    }
    if (params_.gicp && has_gicp_clouds(source, target)) {
      run_gicp(params_, source, target, result.transform, result);
    }
    return result;
  }
  return {};
}

PairwiseResult PairwiseMatcher::refine(const MatchCloud& source, const MatchCloud& target,
                                       const Eigen::Matrix4d& T_target_source) const {
  PairwiseResult result;
  result.transform = T_target_source;
  if (!has_gicp_clouds(source, target)) return result;
  run_gicp(params_, source, target, T_target_source, result);
  result.valid = result.gicp_converged;
  return result;
}

}  // namespace mrlr
