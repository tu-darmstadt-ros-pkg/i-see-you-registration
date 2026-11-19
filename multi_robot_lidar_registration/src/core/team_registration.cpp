#include "multi_robot_lidar_registration/team_registration.hpp"

#include "multi_robot_lidar_registration/pose_graph.hpp"

#include <tbb/global_control.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>
#include <sstream>

namespace mrlr {

namespace {

double rotation_angle_deg(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  const double cos_angle = std::clamp(((a.transpose() * b).trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cos_angle) * 180.0 / M_PI;
}

/// All pairs of a team, addressed by the two robot indices in any order.
class PairTable {
 public:
  explicit PairTable(int num_robots) : n_(num_robots) {
    for (int i = 0; i < n_; ++i) {
      for (int j = i + 1; j < n_; ++j) {
        pairs_.emplace_back();
        pairs_.back().source = i;
        pairs_.back().target = j;
      }
    }
  }

  PairReport& at(int a, int b) {
    const int i = std::min(a, b), j = std::max(a, b);
    return pairs_[i * n_ - i * (i + 1) / 2 + (j - i - 1)];
  }

  /// Transform from robot `from` into the frame of robot `to`.
  Eigen::Matrix4d transform(int to, int from) {
    const PairReport& pair = at(to, from);
    return pair.target == to ? pair.T_target_source : pair.T_target_source.inverse().eval();
  }

  std::vector<PairReport>& all() { return pairs_; }

 private:
  int n_;
  std::vector<PairReport> pairs_;
};

class TeamRegistration {
 public:
  TeamRegistration(const std::vector<Robot>& robots, const RegistrationParams& params)
      : robots_(robots),
        params_(params),
        n_(static_cast<int>(robots.size())),
        matcher_(params.matcher),
        pairs_(n_),
        tree_(n_) {}

  TeamResult run() {
    for (const auto& robot : robots_) clouds_.push_back(matcher_.prepare(robot.cloud));

    register_all_pairs();
    build_spanning_tree();

    TeamResult result;
    result.placed.assign(n_, false);
    result.T_reference_robot.assign(n_, Eigen::Matrix4d::Identity());

    const int root = select_root();
    if (root >= 0) {
      compose_poses_along_tree(root, result);
      if (n_ >= 3) {
        retry_rejected_pairs(result);
        optimize(root, result);
      }
      result.reference = root;
    }
    result.pairs = pairs_.all();

    const auto num_placed = std::count(result.placed.begin(), result.placed.end(), true);
    std::ostringstream line;
    line << "registered " << num_placed << "/" << n_ << " robots";
    if (root >= 0) line << ", reference " << robots_[root].name;
    log(line.str());
    return result;
  }

 private:
  void log(const std::string& line) const {
    if (params_.log) params_.log(line);
  }

  void log_pair(const char* stage, const PairReport& pair) const {
    std::ostringstream line;
    line << stage << " " << robots_[pair.source].name << " -> " << robots_[pair.target].name << ": "
         << (pair.accepted ? "accepted" : pair.matched ? "rejected" : "no match")
         << ", inliers " << pair.num_inliers;
    if (pair.matched) {
      line << ", gicp fitness " << std::fixed << std::setprecision(2) << pair.gicp_fitness
           << ", box " << to_string(pair.box_check) << ", observation "
           << to_string(pair.observation_check);
    }
    log(line.str());
  }

  /// Runs the plausibility checks on a pair that has a transform.
  void check(PairReport& pair) const {
    const Robot& source = robots_[pair.source];
    const Robot& target = robots_[pair.target];
    pair.box_check =
        check_box_overlap(source, target, pair.T_target_source, params_.box_overlap_margin);
    pair.observation_check =
        params_.mutual_observation_check
            ? check_mutual_observation(source, target, pair.T_target_source,
                                       params_.mutual_observation)
            : CheckOutcome::kNotRun;
    pair.accepted = pair.box_check != CheckOutcome::kRejected &&
                    pair.observation_check != CheckOutcome::kRejected;
  }

  void register_all_pairs() {
    for (auto& pair : pairs_.all()) {
      const PairwiseResult reg = matcher_.match(clouds_[pair.source], clouds_[pair.target]);
      pair.matched = reg.valid;
      pair.T_target_source = reg.transform;
      pair.num_inliers = reg.num_inliers;
      pair.gicp_fitness = reg.gicp_fitness;
      if (pair.matched) check(pair);
      log_pair("pair", pair);
    }
  }

  /// Maximum spanning tree (or forest) over the accepted pairs, weighted by
  /// the inlier count of the global registration (Kruskal).
  void build_spanning_tree() {
    std::vector<PairReport*> edges;
    for (auto& pair : pairs_.all()) {
      if (pair.accepted) edges.push_back(&pair);
    }
    std::stable_sort(edges.begin(), edges.end(), [](const PairReport* a, const PairReport* b) {
      return a->num_inliers > b->num_inliers;
    });

    std::vector<int> parent(n_);
    std::iota(parent.begin(), parent.end(), 0);
    const auto find = [&parent](int x) {
      while (parent[x] != x) x = parent[x] = parent[parent[x]];
      return x;
    };
    for (PairReport* edge : edges) {
      const int a = find(edge->source), b = find(edge->target);
      if (a == b) continue;
      parent[a] = b;
      edge->in_tree = true;
      tree_[edge->source].push_back(edge->target);
      tree_[edge->target].push_back(edge->source);
    }
  }

  std::vector<int> component_of(int start) const {
    std::vector<int> component{start};
    std::vector<bool> seen(n_, false);
    seen[start] = true;
    for (std::size_t k = 0; k < component.size(); ++k) {
      for (int next : tree_[component[k]]) {
        if (!seen[next]) {
          seen[next] = true;
          component.push_back(next);
        }
      }
    }
    return component;
  }

  /// The reference robot: in the largest connected component, the robot with
  /// the most inliers in its weakest pairwise registration to another member,
  /// whether that pair was accepted or not.
  int select_root() {
    // Visit the robots by name, so that the choice between equally good
    // candidates does not depend on the input order.
    std::vector<int> by_name(n_);
    std::iota(by_name.begin(), by_name.end(), 0);
    std::sort(by_name.begin(), by_name.end(),
              [this](int a, int b) { return robots_[a].name < robots_[b].name; });

    int root = -1;
    std::size_t best_size = 0;
    std::size_t best_weakest = 0;
    std::vector<bool> seen(n_, false);
    for (int start : by_name) {
      if (seen[start]) continue;
      std::vector<int> component = component_of(start);
      for (int member : component) seen[member] = true;
      // A robot without an accepted pair is not registered to anything.
      if (component.size() < 2 || component.size() < best_size) continue;
      if (component.size() > best_size) {
        best_size = component.size();
        best_weakest = 0;
        root = -1;
      }
      std::sort(component.begin(), component.end(),
                [this](int a, int b) { return robots_[a].name < robots_[b].name; });
      for (int candidate : component) {
        std::size_t weakest = std::numeric_limits<std::size_t>::max();
        for (int other : component) {
          if (other != candidate) weakest = std::min(weakest, pairs_.at(candidate, other).num_inliers);
        }
        if (root < 0 || weakest > best_weakest) {
          root = candidate;
          best_weakest = weakest;
        }
      }
    }
    return root;
  }

  void compose_poses_along_tree(int root, TeamResult& result) {
    std::queue<int> queue;
    queue.push(root);
    result.placed[root] = true;
    while (!queue.empty()) {
      const int parent = queue.front();
      queue.pop();
      for (int child : tree_[parent]) {
        if (result.placed[child]) continue;
        result.T_reference_robot[child] =
            result.T_reference_robot[parent] * pairs_.transform(parent, child);
        result.placed[child] = true;
        queue.push(child);
      }
    }
  }

  /// A pair that failed directly gets a second chance: both robots are placed
  /// through the tree, so their relative pose is known approximately and GICP
  /// can refine it. The result must stay close to that pose and pass the same
  /// checks. The tree is not changed; a pair between two robots other than
  /// the reference becomes an additional pose-graph constraint.
  void retry_rejected_pairs(const TeamResult& result) {
    for (auto& pair : pairs_.all()) {
      if (pair.accepted || !result.placed[pair.source] || !result.placed[pair.target]) continue;

      const Eigen::Matrix4d seed =
          result.T_reference_robot[pair.target].inverse() * result.T_reference_robot[pair.source];
      const PairwiseResult reg = matcher_.refine(clouds_[pair.source], clouds_[pair.target], seed);
      if (!reg.valid) continue;

      const double translation =
          (reg.transform.block<3, 1>(0, 3) - seed.block<3, 1>(0, 3)).norm();
      const double rotation =
          rotation_angle_deg(seed.block<3, 3>(0, 0), reg.transform.block<3, 3>(0, 0));
      if (translation > params_.retry_max_translation ||
          rotation > params_.retry_max_rotation_deg) {
        continue;
      }

      PairReport retried = pair;
      retried.matched = true;
      retried.T_target_source = reg.transform;
      retried.gicp_fitness = reg.gicp_fitness;
      check(retried);
      if (!retried.accepted) continue;
      retried.retried = true;
      pair = retried;
      log_pair("retry", pair);
    }
  }

  /// Pose-graph optimisation over the placed robots. Every robot is tied to
  /// the reference by its pose composed along the tree, and every accepted
  /// pair between two other robots adds a constraint between them.
  void optimize(int root, TeamResult& result) {
    std::vector<int> node_of(n_, -1);
    std::vector<int> robot_of;
    for (int i = 0; i < n_; ++i) {
      if (result.placed[i]) {
        node_of[i] = static_cast<int>(robot_of.size());
        robot_of.push_back(i);
      }
    }

    std::vector<Eigen::Matrix4d> poses;
    std::vector<PoseGraphEdge> edges;
    for (int robot : robot_of) {
      poses.push_back(result.T_reference_robot[robot]);
      if (robot != root) {
        edges.push_back({node_of[root], node_of[robot], poses.back(), params_.pose_graph_sigma});
      }
    }
    for (const auto& pair : pairs_.all()) {
      if (!pair.accepted || pair.source == root || pair.target == root) continue;
      if (node_of[pair.source] < 0 || node_of[pair.target] < 0) continue;
      const double sigma = params_.pose_graph_sigma *
                           (1.0 + params_.pose_graph_fitness_scale * pair.gicp_fitness);
      edges.push_back({node_of[pair.target], node_of[pair.source], pair.T_target_source, sigma});
    }

    poses = optimize_pose_graph(poses, node_of[root], edges);
    for (std::size_t node = 0; node < robot_of.size(); ++node) {
      result.T_reference_robot[robot_of[node]] = poses[node];
    }
  }

  const std::vector<Robot>& robots_;
  const RegistrationParams& params_;
  const int n_;
  PairwiseMatcher matcher_;
  std::vector<MatchCloud> clouds_;
  PairTable pairs_;
  std::vector<std::vector<int>> tree_;  ///< adjacency list of the spanning forest
};

}  // namespace

bool TeamResult::success() const {
  return !placed.empty() && std::all_of(placed.begin(), placed.end(), [](bool p) { return p; });
}

TeamResult register_team(const std::vector<Robot>& robots, const RegistrationParams& params) {
  std::unique_ptr<tbb::global_control> single_thread;
  if (params.deterministic) {
    single_thread = std::make_unique<tbb::global_control>(
        tbb::global_control::max_allowed_parallelism, 1);
  }
  return TeamRegistration(robots, params).run();
}

}  // namespace mrlr
