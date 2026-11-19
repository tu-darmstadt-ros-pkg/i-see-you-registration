#include "result_viewer.hpp"

#include <glk/pointcloud_buffer.hpp>
#include <glk/primitives/primitives.hpp>
#include <glk/thin_lines.hpp>
#include <guik/viewer/light_viewer.hpp>
#include <imgui.h>

#include <array>

namespace mrlr {

namespace {

const std::array<Eigen::Vector4f, 6> kRobotColors = {{
    {0.26f, 0.63f, 0.95f, 1.0f},  // blue
    {0.98f, 0.60f, 0.20f, 1.0f},  // orange
    {0.40f, 0.82f, 0.45f, 1.0f},  // green
    {0.90f, 0.40f, 0.75f, 1.0f},  // pink
    {0.95f, 0.85f, 0.30f, 1.0f},  // yellow
    {0.45f, 0.85f, 0.85f, 1.0f},  // cyan
}};
const Eigen::Vector4f kGreen(0.3f, 0.9f, 0.3f, 1.0f);
const Eigen::Vector4f kRed(0.95f, 0.3f, 0.3f, 1.0f);
const Eigen::Vector4f kGray(0.6f, 0.6f, 0.6f, 1.0f);

ImVec4 to_imgui(const Eigen::Vector4f& c) { return {c.x(), c.y(), c.z(), c.w()}; }

void draw_scene(guik::LightViewer& viewer, const std::vector<Robot>& robots,
                const TeamResult& result) {
  for (std::size_t i = 0; i < robots.size(); ++i) {
    if (!result.placed[i]) continue;
    const Robot& robot = robots[i];
    const Eigen::Matrix4f T = result.T_reference_robot[i].cast<float>();
    const std::string id = std::to_string(i);

    std::vector<Eigen::Vector3f> points;
    points.reserve(robot.cloud->size());
    for (const auto& p : robot.cloud->points) points.emplace_back(p.x, p.y, p.z);
    viewer.update_drawable("cloud_" + id, std::make_shared<glk::PointCloudBuffer>(points),
                           guik::FlatColor(kRobotColors[i % kRobotColors.size()], T));

    // Unit cube scaled and rotated onto the robot box.
    Eigen::Matrix4f box = Eigen::Matrix4f::Identity();
    box.block<3, 3>(0, 0) =
        (robot.box.axes * (2.0 * robot.box.half_extents).asDiagonal()).cast<float>();
    box.block<3, 1>(0, 3) = robot.box.center.cast<float>();
    viewer.update_drawable("box_" + id, glk::Primitives::wire_cube(),
                           guik::FlatColor(kRobotColors[i % kRobotColors.size()], T * box));
    viewer.update_drawable("frame_" + id, glk::Primitives::coordinate_system(),
                           guik::VertexColor(T));
  }

  // One line per pair between the two robot bodies.
  std::vector<Eigen::Vector3f> vertices;
  std::vector<Eigen::Vector4f> colors;
  for (const auto& pair : result.pairs) {
    if (!result.placed[pair.source] || !result.placed[pair.target]) continue;
    for (int robot : {pair.source, pair.target}) {
      const Eigen::Vector4d center =
          result.T_reference_robot[robot] * robots[robot].box.center.homogeneous();
      vertices.push_back(center.head<3>().cast<float>());
      colors.push_back(pair.accepted ? kGreen : pair.matched ? kRed : kGray);
    }
  }
  if (!vertices.empty()) {
    auto lines = std::make_shared<glk::ThinLines>(vertices, colors);
    lines->set_line_width(2.0f);
    viewer.update_drawable("pairs", lines, guik::VertexColor());
  }
}

}  // namespace

ResultViewer::ResultViewer() {
  auto* viewer = guik::LightViewer::instance(Eigen::Vector2i(1600, 1000));
  viewer->set_clear_color(Eigen::Vector4f(0.12f, 0.13f, 0.14f, 1.0f));
  ImGui::GetIO().IniFilename = nullptr;
  viewer->register_ui_callback("panel", [this] {
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
    ImGui::Begin("Multi-Robot LiDAR Registration", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    if (showing_result_) {
      draw_result_panel();
    } else {
      draw_status_panel();
    }
    ImGui::End();
  });
}

ResultViewer::~ResultViewer() { guik::LightViewer::destroy(); }

bool ResultViewer::spin_once() { return guik::LightViewer::instance()->spin_once(); }

ResultViewer::Action ResultViewer::take_action() {
  const Action action = action_;
  action_ = Action::kNone;
  return action;
}

void ResultViewer::show_status(const std::string& headline,
                               const std::vector<std::string>& lines, bool failed) {
  if (showing_result_) guik::LightViewer::instance()->clear_drawables();
  showing_result_ = false;
  headline_ = headline;
  lines_ = lines;
  failed_ = failed;
}

void ResultViewer::show_result(const std::vector<Robot>& robots, const TeamResult& result) {
  robots_ = robots;
  result_ = result;
  published_.clear();
  showing_result_ = true;
  auto* viewer = guik::LightViewer::instance();
  viewer->clear_drawables();
  draw_scene(*viewer, robots_, result_);
}

void ResultViewer::draw_status_panel() {
  ImGui::TextColored(to_imgui(failed_ ? kRed : kGreen), "%s", headline_.c_str());
  if (!lines_.empty()) ImGui::Separator();
  for (const auto& line : lines_) ImGui::TextUnformatted(line.c_str());
  if (!failed_) return;

  ImGui::Separator();
  const ImVec2 size(130, 32);
  if (ImGui::Button("Try again", size)) action_ = Action::kRetry;
  ImGui::SameLine();
  if (ImGui::Button("Close", size)) action_ = Action::kClose;
}

void ResultViewer::draw_result_panel() {
  const std::vector<Robot>& robots = robots_;
  const TeamResult& result = result_;
  if (result.success()) {
    ImGui::TextColored(to_imgui(kGreen), "All %zu robots registered", robots.size());
  } else {
    ImGui::TextColored(to_imgui(kRed), "Not all robots could be registered");
  }

  ImGui::Separator();
  for (std::size_t i = 0; i < robots.size(); ++i) {
    ImGui::TextColored(to_imgui(kRobotColors[i % kRobotColors.size()]), "%s",
                       robots[i].name.c_str());
    ImGui::SameLine(160);
    if (static_cast<int>(i) == result.reference) {
      ImGui::Text("reference");
    } else if (result.placed[i]) {
      const Eigen::Vector3d t = result.T_reference_robot[i].block<3, 1>(0, 3);
      ImGui::Text("x %.2f  y %.2f  z %.2f m", t.x(), t.y(), t.z());
    } else {
      ImGui::TextColored(to_imgui(kRed), "not registered");
    }
  }

  ImGui::Separator();
  if (ImGui::BeginTable("pairs", 5, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg)) {
    for (const char* header : {"Pair", "Inliers", "Box check", "Observation", "Result"}) {
      ImGui::TableSetupColumn(header);
    }
    ImGui::TableHeadersRow();
    for (const auto& pair : result.pairs) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::Text("%s - %s", robots[pair.source].name.c_str(), robots[pair.target].name.c_str());
      ImGui::TableNextColumn();
      ImGui::Text("%zu", pair.num_inliers);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(to_string(pair.box_check));
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(to_string(pair.observation_check));
      ImGui::TableNextColumn();
      if (pair.accepted) {
        ImGui::TextColored(to_imgui(kGreen), pair.retried ? "accepted (retry)" : "accepted");
      } else {
        ImGui::TextColored(to_imgui(pair.matched ? kRed : kGray),
                           pair.matched ? "rejected" : "no match");
      }
    }
    ImGui::EndTable();
  }

  ImGui::Separator();
  const ImVec2 size(130, 32);
  if (published_.empty()) {
    ImGui::BeginDisabled(result.reference < 0);
    if (ImGui::Button("Accept", size)) action_ = Action::kAccept;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Publish the transforms");
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Reject", size)) action_ = Action::kClose;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Close without publishing");
  } else {
    ImGui::TextColored(to_imgui(kGreen), "%s", published_.c_str());
    ImGui::TextUnformatted("They stay available while this window is open.");
    if (ImGui::Button("Close", size)) action_ = Action::kClose;
  }
  ImGui::SameLine();
  if (ImGui::Button("Register again", size)) action_ = Action::kRetry;
  if (ImGui::IsItemHovered()) ImGui::SetTooltip("Collect new scans and register again");
}

}  // namespace mrlr
