#pragma once

#include "multi_robot_lidar_registration/team_registration.hpp"

#include <string>
#include <vector>

namespace mrlr {

/// Window that follows a registration from collecting the scans to the
/// result: a status panel while the node works, then the aligned scans, the
/// robot boxes and the outcome of every pair, with buttons to accept the
/// result or start over. Must be created and used from the main thread.
class ResultViewer {
 public:
  /// What the operator asked for since the last call to `take_action()`.
  enum class Action { kNone, kAccept, kRetry, kClose };

  ResultViewer();
  ~ResultViewer();

  /// Draws one frame. Returns false once the window has been closed.
  bool spin_once();

  /// Shows a headline and progress lines instead of a result. With `failed`,
  /// the panel offers to try again.
  void show_status(const std::string& headline, const std::vector<std::string>& lines,
                   bool failed = false);

  /// Shows a registration result and waits for the operator's decision.
  void show_result(const std::vector<Robot>& robots, const TeamResult& result);

  /// Replaces the accept/reject buttons with a confirmation, after the
  /// result has been published.
  void set_published(const std::string& confirmation) { published_ = confirmation; }

  Action take_action();

 private:
  void draw_status_panel();
  void draw_result_panel();

  bool showing_result_ = false;
  std::string headline_;
  std::vector<std::string> lines_;
  bool failed_ = false;
  std::vector<Robot> robots_;
  TeamResult result_;
  std::string published_;
  Action action_ = Action::kNone;
};

}  // namespace mrlr
