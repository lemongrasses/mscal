// camera_panel.cpp — read-only camera artifact UI (M5h).

#include "workbench/camera_panel.hpp"

#include <cstdio>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

ImVec4 status_text_color(const std::string& status) {
  if (status == "passed") {
    return ImVec4(0.25f, 0.82f, 0.38f, 1.0f);
  }
  if (status == "passed_with_warnings") {
    return ImVec4(0.92f, 0.78f, 0.22f, 1.0f);
  }
  if (status == "failed") {
    return ImVec4(0.92f, 0.32f, 0.32f, 1.0f);
  }
  return ImGui::GetStyle().Colors[ImGuiCol_Text];
}

void draw_status_badge(const std::string& status) {
  const char* label =
      status.empty() ? "unknown" : status.c_str();
  ImGui::PushStyleColor(ImGuiCol_Text, status_text_color(status));
  ImGui::TextUnformatted(label);
  ImGui::PopStyleColor();
}

void draw_scalar_row(const char* label, const char* value) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::TextUnformatted(label);
  ImGui::TableSetColumnIndex(1);
  ImGui::TextUnformatted(value);
}

void draw_double_row(const char* label, double value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%.4f", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

void draw_size_row(const char* label, std::size_t value, bool has) {
  char buf[64];
  if (has) {
    std::snprintf(buf, sizeof(buf), "%zu", value);
  } else {
    std::snprintf(buf, sizeof(buf), "n/a");
  }
  draw_scalar_row(label, buf);
}

const char* na_or(const std::string& s) {
  return s.empty() ? "n/a" : s.c_str();
}

void draw_string_list(const char* title, const std::vector<std::string>& items) {
  ImGui::TextUnformatted(title);
  if (items.empty()) {
    ImGui::TextDisabled("  (none)");
    return;
  }
  for (const auto& item : items) {
    ImGui::BulletText("%s", item.c_str());
  }
}

void draw_camera_result_section(const CameraArtifactSummary& c) {
  ImGui::TextUnformatted("Camera calibration result");
  ImGui::Separator();
  ImGui::TextUnformatted("status");
  ImGui::SameLine();
  draw_status_badge(c.status);
  if (ImGui::BeginTable("camera_result", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("sensor_id", na_or(c.sensor_id));
    draw_scalar_row("solver_name", na_or(c.solver_name));
    draw_scalar_row("camera_model", na_or(c.camera_model));
    if (c.has_image_width && c.has_image_height) {
      char size_buf[64];
      std::snprintf(size_buf, sizeof(size_buf), "%zux%zu", c.image_width,
                    c.image_height);
      draw_scalar_row("image_size", size_buf);
    } else {
      draw_scalar_row("image_size", "n/a");
    }
    draw_size_row("view_count", c.view_count, c.has_view_count);
    draw_size_row("observation_count", c.observation_count,
                  c.has_observation_count);
    draw_double_row("rms_reprojection_error", c.rms_reprojection_error,
                    c.has_rms);
    ImGui::EndTable();
  }
}

void draw_intrinsics_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Intrinsics");
  ImGui::Separator();
  if (ImGui::BeginTable("camera_intrinsics", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_double_row("fx", c.fx, c.has_fx);
    draw_double_row("fy", c.fy, c.has_fy);
    draw_double_row("cx", c.cx, c.has_cx);
    draw_double_row("cy", c.cy, c.has_cy);
    ImGui::EndTable();
  }
  ImGui::TextUnformatted("distortion coefficients");
  if (c.distortion_coefficients.empty()) {
    ImGui::TextDisabled("  n/a");
  } else {
    if (ImGui::BeginTable("distortion_coeffs", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      ImGui::TableSetupColumn("index");
      ImGui::TableSetupColumn("value");
      ImGui::TableHeadersRow();
      for (std::size_t i = 0; i < c.distortion_coefficients.size(); ++i) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::Text("%zu", i);
        ImGui::TableSetColumnIndex(1);
        ImGui::Text("%.6f", c.distortion_coefficients[i]);
      }
      ImGui::EndTable();
    }
  }
}

void draw_quality_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Quality summary");
  ImGui::Separator();
  if (ImGui::BeginTable("camera_quality", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("status", na_or(c.status));
    draw_scalar_row("profile", na_or(c.profile));
    ImGui::EndTable();
  }
  draw_string_list("warnings:", c.warnings);
  draw_string_list("rejection reasons:", c.rejection_reasons);
  ImGui::TextUnformatted("checks");
  if (c.checks.empty()) {
    ImGui::TextDisabled("  n/a");
  } else if (ImGui::BeginTable("quality_checks", 2,
                               ImGuiTableFlags_Borders |
                                   ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("check");
    ImGui::TableSetupColumn("ok");
    ImGui::TableHeadersRow();
    for (const auto& entry : c.checks) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(entry.first.c_str());
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(entry.second ? "true" : "false");
    }
    ImGui::EndTable();
  }
}

void draw_reprojection_metrics_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Reprojection metrics");
  ImGui::Separator();
  if (ImGui::BeginTable("reproj_metrics", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_double_row("reprojection_rmse_px", c.reprojection_rmse_px,
                    c.has_reproj_rmse);
    draw_double_row("reprojection_mean_error_px",
                    c.reprojection_mean_error_px, c.has_reproj_mean);
    draw_double_row("reprojection_median_error_px",
                    c.reprojection_median_error_px, c.has_reproj_median);
    draw_double_row("reprojection_max_error_px", c.reprojection_max_error_px,
                    c.has_reproj_max);
    draw_double_row("worst_view_rmse_px", c.worst_view_rmse_px,
                    c.has_worst_view_rmse);
    draw_double_row("worst_view_max_error_px", c.worst_view_max_error_px,
                    c.has_worst_view_max);
    draw_size_row("views_over_max_error_threshold",
                  c.views_over_max_error_threshold, c.has_views_over_max);
    draw_size_row("views_over_rmse_threshold", c.views_over_rmse_threshold,
                  c.has_views_over_rmse);
    draw_size_row("report_total_point_count", c.report_total_point_count,
                  c.has_report_total_points);
    ImGui::EndTable();
  }
}

void draw_top_views_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Top reprojection views");
  ImGui::Separator();
  const auto top = top_views_by_max_error(c.views, 5);
  if (top.empty()) {
    ImGui::TextDisabled("No views available.");
    return;
  }
  if (ImGui::BeginTable("top_views", 6,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollX)) {
    ImGui::TableSetupColumn("frame_path");
    ImGui::TableSetupColumn("view_index");
    ImGui::TableSetupColumn("rmse_px");
    ImGui::TableSetupColumn("mean_error_px");
    ImGui::TableSetupColumn("max_error_px");
    ImGui::TableSetupColumn("pose_ok");
    ImGui::TableHeadersRow();
    for (const auto& v : top) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(
          v.frame_path.empty() ? "n/a" : v.frame_path.c_str());
      ImGui::TableSetColumnIndex(1);
      ImGui::Text("%zu", v.view_index);
      ImGui::TableSetColumnIndex(2);
      if (v.has_rmse_px) {
        ImGui::Text("%.4f", v.rmse_px);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(3);
      if (v.has_mean_error_px) {
        ImGui::Text("%.4f", v.mean_error_px);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(4);
      if (v.has_max_error_px) {
        ImGui::Text("%.4f", v.max_error_px);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(5);
      if (v.has_pose_ok) {
        ImGui::TextUnformatted(v.pose_ok ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
    }
    ImGui::EndTable();
  }
}

}  // namespace

void draw_camera_artifact_panel(const CameraArtifactSummary& camera) {
  draw_camera_result_section(camera);
  draw_intrinsics_section(camera);
  draw_quality_section(camera);
  draw_reprojection_metrics_section(camera);
  draw_top_views_section(camera);
}

}  // namespace mscal::gui::workbench
