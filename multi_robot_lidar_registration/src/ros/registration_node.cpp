// Registers a team of robots from one LiDAR scan per robot and publishes the
// result as static transforms between the robot frames.

#include "multi_robot_lidar_registration/config.hpp"
#include "multi_robot_lidar_registration/team_registration.hpp"
#include "scan_collector.hpp"
#ifdef MRLR_WITH_VIEWER
#include "result_viewer.hpp"
#endif

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <chrono>
#include <fstream>
#include <future>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>

namespace mrlr {
namespace {

#ifdef MRLR_WITH_VIEWER
constexpr bool kHasViewer = true;
#else
constexpr bool kHasViewer = false;
#endif

/// The registration result between the frames the scans arrived in, which is
/// what the rest of the system knows.
struct Outcome {
  std::vector<PreparedRobot> robots;
  std::vector<std::string> frame_ids;
  TeamResult result;  ///< between the gravity-aligned frames

  int reference() const { return result.reference; }

  /// Pose of robot `i` in the input frame of the reference robot.
  Eigen::Matrix4d pose(int i) const {
    return robots[reference()].T_level_input.inverse() * result.T_reference_robot[i] *
           robots[i].T_level_input;
  }

  /// A pairwise registration between the input frames of the two robots.
  Eigen::Matrix4d pair_transform(const PairReport& pair) const {
    return robots[pair.target].T_level_input.inverse() * pair.T_target_source *
           robots[pair.source].T_level_input;
  }
};

/// Makes robot `reference` the common frame, if it has been placed.
void change_reference(TeamResult& result, int reference) {
  if (reference < 0 || result.reference < 0 || !result.placed[reference]) return;
  const Eigen::Matrix4d T_new_old = result.T_reference_robot[reference].inverse();
  for (auto& T : result.T_reference_robot) T = T_new_old * T;
  result.T_reference_robot[reference].setIdentity();
  result.reference = reference;
}

void write_matrix(std::ostream& os, const Eigen::Matrix4d& T, const char* indent) {
  for (int r = 0; r < 4; ++r) {
    os << indent << "- [" << T(r, 0) << ", " << T(r, 1) << ", " << T(r, 2) << ", " << T(r, 3)
       << "]\n";
  }
}

void write_result(const std::string& path, const Outcome& outcome) {
  std::ofstream os(path);
  if (!os) throw std::runtime_error("cannot write " + path);
  const TeamResult& result = outcome.result;
  os << std::setprecision(10);
  os << "success: " << (result.success() ? "true" : "false") << "\n";
  os << "reference: " << (result.reference < 0 ? "~" : outcome.robots[result.reference].robot.name)
     << "\n";
  os << "# Pose of every registered robot in the frame of the reference robot.\n";
  os << "robots:\n";
  for (std::size_t i = 0; i < outcome.robots.size(); ++i) {
    os << "  " << outcome.robots[i].robot.name << ":\n";
    os << "    frame_id: " << outcome.frame_ids[i] << "\n";
    os << "    registered: " << (result.placed[i] ? "true" : "false") << "\n";
    if (result.placed[i]) {
      os << "    transform:\n";
      write_matrix(os, outcome.pose(i), "      ");
    }
  }
  os << "# Pairwise registrations, transform from source into target.\n";
  os << "pairs:\n";
  for (const auto& pair : result.pairs) {
    os << "  - source: " << outcome.robots[pair.source].robot.name << "\n";
    os << "    target: " << outcome.robots[pair.target].robot.name << "\n";
    os << "    accepted: " << (pair.accepted ? "true" : "false") << "\n";
    os << "    inliers: " << pair.num_inliers << "\n";
    os << "    gicp_fitness: " << pair.gicp_fitness << "\n";
    os << "    box_check: " << to_string(pair.box_check) << "\n";
    os << "    observation_check: " << to_string(pair.observation_check) << "\n";
    os << "    in_tree: " << (pair.in_tree ? "true" : "false") << "\n";
    os << "    retried: " << (pair.retried ? "true" : "false") << "\n";
    if (pair.matched) {
      os << "    transform:\n";
      write_matrix(os, outcome.pair_transform(pair), "      ");
    }
  }
}

class RegistrationNode : public rclcpp::Node {
  using Clock = std::chrono::steady_clock;

 public:
  RegistrationNode() : Node("multi_robot_lidar_registration") {
    const std::string config_file = declare_parameter<std::string>("config_file", "");
    use_viewer_ = declare_parameter<bool>("gui", kHasViewer);
    output_file_ = declare_parameter<std::string>("output_file", "");
    keep_alive_ = declare_parameter<bool>("keep_alive", true);

    if (config_file.empty()) throw std::runtime_error("parameter 'config_file' is not set");
    if (use_viewer_ && !kHasViewer) {
      throw std::runtime_error("built without Iridescence; run with gui:=false");
    }
    config_ = load_config(config_file);
    config_.registration.log = [this](const std::string& line) { log(line); };
  }

  void run() {
    executor_.add_node(get_node_base_interface());
    if (use_viewer_) {
      run_with_viewer();
    } else {
      run_headless();
    }
  }

 private:
  /// Registers once and publishes the result without confirmation.
  void run_headless() {
    ScanCollector collector(*this, config_.robots);
    const auto deadline = timeout_from_now();
    while (rclcpp::ok() && !collector.missing().empty()) {
      if (Clock::now() > deadline) throw std::runtime_error(missing_message(collector));
      executor_.spin_some(std::chrono::milliseconds(50));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (!rclcpp::ok()) return;
    collector.finish();

    const Outcome outcome = compute(collector);
    if (outcome.reference() < 0) {
      RCLCPP_WARN(get_logger(), "Registration failed, nothing published");
      return;
    }
    publish(outcome);
    if (keep_alive_) executor_.spin();  // keeps /tf_static available
  }

#ifdef MRLR_WITH_VIEWER
  /// Keeps a window open that shows the progress and then the result. The
  /// operator accepts or rejects it there and can start over any time.
  void run_with_viewer() {
    enum class Phase { kCollecting, kComputing, kResult, kFailed };
    ResultViewer viewer;
    Phase phase = Phase::kCollecting;
    std::unique_ptr<ScanCollector> collector;
    Clock::time_point deadline;
    std::future<Outcome> job;  // the registration runs here, the window stays responsive
    std::optional<Outcome> outcome;
    std::string error;

    const auto start = [&] {
      clear_progress();
      collector = std::make_unique<ScanCollector>(*this, config_.robots);
      deadline = timeout_from_now();
      phase = Phase::kCollecting;
    };
    start();

    while (rclcpp::ok() && viewer.spin_once()) {
      executor_.spin_some();

      if (phase == Phase::kCollecting) {
        if (collector->missing().empty()) {
          collector->finish();
          job = std::async(std::launch::async, [this, &collector] { return compute(*collector); });
          phase = Phase::kComputing;
        } else if (Clock::now() > deadline) {
          error = missing_message(*collector);
          RCLCPP_ERROR(get_logger(), "%s", error.c_str());
          phase = Phase::kFailed;
        } else {
          viewer.show_status("Waiting for scans...", collector->status());
        }
      } else if (phase == Phase::kComputing) {
        if (job.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
          viewer.show_status("Registering...", progress());
        } else {
          try {
            outcome = job.get();
            std::vector<Robot> robots;
            for (const auto& robot : outcome->robots) robots.push_back(robot.robot);
            viewer.show_result(robots, outcome->result);
            phase = Phase::kResult;
          } catch (const std::exception& e) {
            error = e.what();
            RCLCPP_ERROR(get_logger(), "%s", error.c_str());
            phase = Phase::kFailed;
          }
        }
      }
      if (phase == Phase::kFailed) viewer.show_status("Registration failed", {error}, true);

      switch (viewer.take_action()) {
        case ResultViewer::Action::kAccept:
          viewer.set_published("Published " + std::to_string(publish(*outcome)) +
                               " transform(s) on /tf_static");
          break;
        case ResultViewer::Action::kRetry:
          start();
          break;
        case ResultViewer::Action::kClose:
          return;
        case ResultViewer::Action::kNone:
          break;
      }
    }
    if (job.valid()) job.wait();  // closed while registering
  }
#else
  void run_with_viewer() {}
#endif

  std::chrono::steady_clock::time_point timeout_from_now() const {
    return Clock::now() + std::chrono::duration_cast<Clock::duration>(
                              std::chrono::duration<double>(config_.timeout));
  }

  static std::string missing_message(const ScanCollector& collector) {
    std::string message = "No complete scan received from:";
    for (const auto& name : collector.missing()) message += " " + name;
    return message;
  }

  /// Prepares the scans, registers the team and writes the output file.
  /// Does not touch the node apart from logging, so it may run in a thread.
  Outcome compute(const ScanCollector& collector) {
    Outcome outcome;
    std::vector<Robot> robots;
    std::set<std::string> frames;
    for (std::size_t i = 0; i < config_.robots.size(); ++i) {
      const RobotConfig& robot = config_.robots[i];
      const bool from_topic = !robot.topic.empty();
      const RawScan scan = from_topic ? collector.scan(i) : load_pcd_scan(robot);
      outcome.robots.push_back(
          prepare_robot(robot, scan, config_.registration.mutual_observation_check));
      robots.push_back(outcome.robots.back().robot);

      std::string frame = robot.frame_id;
      if (frame.empty()) frame = from_topic ? collector.frame_id(i) : robot.name;
      if (!frames.insert(frame).second) {
        throw std::runtime_error("Frame '" + frame + "' is used by more than one robot; set a "
                                 "distinct frame_id for each");
      }
      outcome.frame_ids.push_back(frame);
      log(robot.name + ": " + std::to_string(robots.back().cloud->size()) + " points, frame '" +
          frame + "', " +
          (scan.gravity ? "aligned with the measured acceleration" : "taken as gravity-aligned"));
    }

    outcome.result = register_team(robots, config_.registration);
    for (std::size_t i = 0; i < robots.size(); ++i) {
      if (robots[i].name != config_.reference) continue;
      if (outcome.result.placed[i]) {
        change_reference(outcome.result, static_cast<int>(i));
      } else {
        RCLCPP_WARN(get_logger(), "Reference '%s' is not registered, using '%s' instead",
                    config_.reference.c_str(),
                    outcome.reference() < 0 ? "none" : robots[outcome.reference()].name.c_str());
      }
    }
    if (!output_file_.empty()) write_result(output_file_, outcome);
    return outcome;
  }

  /// Publishes one static transform per registered robot and returns their number.
  std::size_t publish(const Outcome& outcome) {
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    for (std::size_t i = 0; i < outcome.robots.size(); ++i) {
      const std::string& name = outcome.robots[i].robot.name;
      if (!outcome.result.placed[i]) {
        RCLCPP_WARN(get_logger(), "%s is not registered, no transform published", name.c_str());
        continue;
      }
      if (static_cast<int>(i) == outcome.reference()) continue;

      const Eigen::Matrix4d T = outcome.pose(static_cast<int>(i));
      const Eigen::Quaterniond q(Eigen::Matrix3d(T.block<3, 3>(0, 0)));
      geometry_msgs::msg::TransformStamped msg;
      msg.header.stamp = now();
      msg.header.frame_id = outcome.frame_ids[outcome.reference()];
      msg.child_frame_id = outcome.frame_ids[i];
      msg.transform.translation.x = T(0, 3);
      msg.transform.translation.y = T(1, 3);
      msg.transform.translation.z = T(2, 3);
      msg.transform.rotation.x = q.x();
      msg.transform.rotation.y = q.y();
      msg.transform.rotation.z = q.z();
      msg.transform.rotation.w = q.w();
      transforms.push_back(msg);
      RCLCPP_INFO(get_logger(), "Published transform %s -> %s", msg.header.frame_id.c_str(),
                  msg.child_frame_id.c_str());
    }
    // A new broadcaster, so that transforms of an earlier registration that
    // are no longer valid do not stay on /tf_static.
    tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    tf_broadcaster_->sendTransform(transforms);
    return transforms.size();
  }

  // Progress lines, written by the registration and read by the viewer.
  void log(const std::string& line) {
    RCLCPP_INFO(get_logger(), "%s", line.c_str());
    const std::lock_guard<std::mutex> lock(progress_mutex_);
    progress_.push_back(line);
  }
  std::vector<std::string> progress() {
    const std::lock_guard<std::mutex> lock(progress_mutex_);
    return progress_;
  }
  void clear_progress() {
    const std::lock_guard<std::mutex> lock(progress_mutex_);
    progress_.clear();
  }

  Config config_;
  bool use_viewer_ = false;
  bool keep_alive_ = true;
  std::string output_file_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::mutex progress_mutex_;
  std::vector<std::string> progress_;
};

}  // namespace
}  // namespace mrlr

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    std::make_shared<mrlr::RegistrationNode>()->run();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("multi_robot_lidar_registration"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
