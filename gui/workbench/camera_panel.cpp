// camera_panel.cpp — read-only camera artifact UI (M5h).

#include "workbench/camera_panel.hpp"

#include "workbench/camera_image_loader.hpp"
#include "workbench/camera_overlay_association.hpp"
#include "workbench/camera_overlay_consistency.hpp"
#include "workbench/camera_overlay_draw.hpp"
#include "workbench/artifact_residual_discovery.hpp"
#include "workbench/camera_calibration_report_discovery.hpp"
#include "workbench/camera_calibration_report_loader.hpp"
#include "workbench/camera_residual_artifact_loader.hpp"
#include "workbench/camera_residual_association.hpp"
#include "workbench/camera_residual_overlay_model.hpp"
#include "workbench/camera_target_observations_loader.hpp"
#include "workbench/camera_data_source_panel.hpp"
#include "workbench/camera_workflow_config.hpp"
#include "workbench/camera_overlay_session_status.hpp"
#include "workbench/session_file_loader.hpp"
#include "workbench/artifact_load_ux.hpp"
#include "workbench/workbench_shell.hpp"
#include "workbench/workbench_status.hpp"
#include "workbench/camera_view_table.hpp"
#include "workbench/ui_util.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <string>

#include <imgui.h>

namespace mscal::gui::workbench {
namespace {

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

ImVec4 gate_decision_color(const std::string& decision) {
  if (decision == "pass") {
    return ImVec4(0.25f, 0.82f, 0.38f, 1.0f);
  }
  if (decision == "warning") {
    return ImVec4(0.92f, 0.78f, 0.22f, 1.0f);
  }
  if (decision == "fail") {
    return ImVec4(0.92f, 0.32f, 0.32f, 1.0f);
  }
  return ImGui::GetStyle().Colors[ImGuiCol_Text];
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

  if (c.quality_summary_data) {
    const auto& qs = *c.quality_summary_data;
    ImGui::Spacing();
    ImGui::TextUnformatted("Quality Summary");
    ImGui::Separator();
    if (ImGui::BeginTable("quality_summary_table", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      if (!qs.decision_summary.empty()) {
        draw_scalar_row("decision", qs.decision_summary.c_str());
      }
      if (qs.view_count) {
        draw_size_row("view_count", static_cast<std::size_t>(*qs.view_count),
                      true);
      }
      if (qs.correspondence_count) {
        draw_size_row("correspondence_count",
                      static_cast<std::size_t>(*qs.correspondence_count), true);
      }
      if (qs.rms_reprojection_error_px) {
        draw_double_row("rms_reprojection_error_px",
                        *qs.rms_reprojection_error_px, true);
      }
      if (qs.max_reprojection_error_px) {
        draw_double_row("max_reprojection_error_px",
                        *qs.max_reprojection_error_px, true);
      }
      if (qs.mean_reprojection_error_px) {
        draw_double_row("mean_reprojection_error_px",
                        *qs.mean_reprojection_error_px, true);
      }
      if (qs.median_reprojection_error_px) {
        draw_double_row("median_reprojection_error_px",
                        *qs.median_reprojection_error_px, true);
      }
      if (qs.severe_residual_count) {
        draw_size_row("severe_residual_count",
                      static_cast<std::size_t>(*qs.severe_residual_count), true);
      }
      if (qs.severe_residual_fraction) {
        draw_double_row("severe_residual_fraction",
                        *qs.severe_residual_fraction, true);
      }
      ImGui::EndTable();
    }
  }

  if (!c.gate_results.empty()) {
    ImGui::Spacing();
    ImGui::TextUnformatted("Quality Gate Decisions");
    ImGui::Separator();
    if (ImGui::BeginTable("gate_results_table", 6,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                              ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY,
                          ImVec2(0.0f,
                                 bounded_table_height(c.gate_results.size())))) {
      ImGui::TableSetupColumn("gate");
      ImGui::TableSetupColumn("decision");
      ImGui::TableSetupColumn("value");
      ImGui::TableSetupColumn("warn threshold");
      ImGui::TableSetupColumn("fail threshold");
      ImGui::TableSetupColumn("reason");
      ImGui::TableHeadersRow();
      char buf[64];
      for (const auto& gate : c.gate_results) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(gate.name.c_str());
        ImGui::TableSetColumnIndex(1);
        ImGui::PushStyleColor(ImGuiCol_Text, gate_decision_color(gate.decision));
        ImGui::TextUnformatted(gate.decision.empty() ? "n/a"
                                                      : gate.decision.c_str());
        ImGui::PopStyleColor();
        ImGui::TableSetColumnIndex(2);
        if (gate.value) {
          std::snprintf(buf, sizeof(buf), "%.4f", *gate.value);
          ImGui::TextUnformatted(buf);
        } else {
          ImGui::TextDisabled("n/a");
        }
        ImGui::TableSetColumnIndex(3);
        if (gate.warning_threshold) {
          std::snprintf(buf, sizeof(buf), "%.4f", *gate.warning_threshold);
          ImGui::TextUnformatted(buf);
        } else {
          ImGui::TextDisabled("n/a");
        }
        ImGui::TableSetColumnIndex(4);
        if (gate.failure_threshold) {
          std::snprintf(buf, sizeof(buf), "%.4f", *gate.failure_threshold);
          ImGui::TextUnformatted(buf);
        } else {
          ImGui::TextDisabled("n/a");
        }
        ImGui::TableSetColumnIndex(5);
        ImGui::TextUnformatted(gate.reason.c_str());
      }
      ImGui::EndTable();
    }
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

void draw_dataset_preflight_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Dataset preflight");
  ImGui::Separator();
  const auto& p = c.dataset_preflight;
  if (!p.available) {
    ImGui::TextDisabled(
        "Dataset diagnostics unavailable (bundle has no "
        "dataset_quality_summary.yaml).");
    return;
  }

  ImGui::TextUnformatted("readiness");
  ImGui::SameLine();
  ImVec4 color = ImGui::GetStyle().Colors[ImGuiCol_Text];
  if (p.readiness == "ready") {
    color = ImVec4(0.25f, 0.82f, 0.38f, 1.0f);
  } else if (p.readiness == "caution") {
    color = ImVec4(0.92f, 0.78f, 0.22f, 1.0f);
  } else if (p.readiness == "insufficient") {
    color = ImVec4(0.92f, 0.32f, 0.32f, 1.0f);
  }
  draw_badge(p.readiness.empty() ? "n/a" : p.readiness.c_str(), color);
  ImGui::SameLine();
  ImGui::TextDisabled("(advisory only; not a quality gate)");

  if (ImGui::BeginTable("dataset_preflight", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    if (p.total_input_frame_count) {
      draw_size_row("total_input_frame_count",
                    static_cast<std::size_t>(*p.total_input_frame_count), true);
    }
    if (p.detected_view_count) {
      draw_size_row("detected_view_count",
                    static_cast<std::size_t>(*p.detected_view_count), true);
    }
    draw_double_row("detection_ratio", p.detection_ratio.value_or(0.0),
                    p.detection_ratio.has_value());
    if (p.total_observation_count) {
      draw_size_row("total_observation_count",
                    static_cast<std::size_t>(*p.total_observation_count), true);
    }
    if (p.covered_cell_count) {
      draw_size_row("covered_cells_3x3",
                    static_cast<std::size_t>(*p.covered_cell_count), true);
    }
    if (p.corner_covered_count) {
      draw_size_row("corner_cells_covered",
                    static_cast<std::size_t>(*p.corner_covered_count), true);
    }
    if (p.scale_bin_count) {
      draw_size_row("scale_bins",
                    static_cast<std::size_t>(*p.scale_bin_count), true);
    }
    if (p.orientation_bin_count) {
      draw_size_row("orientation_bins",
                    static_cast<std::size_t>(*p.orientation_bin_count), true);
    }
    if (p.redundancy_candidate_count) {
      draw_size_row("redundancy_candidates",
                    static_cast<std::size_t>(*p.redundancy_candidate_count),
                    true);
    }
    ImGui::EndTable();
  }
  if (p.findings.empty()) {
    ImGui::TextDisabled("No dataset findings.");
  } else {
    ImGui::TextUnformatted("Advisory findings:");
    for (const auto& f : p.findings) {
      ImGui::Bullet();
      ImGui::SameLine();
      ImGui::TextWrapped("%s", f.c_str());
    }
  }
  ImGui::TextDisabled(
      "Advisory pre-calibration assessment; no frames were removed and the "
      "quality gate is unaffected.");
}

void draw_quality_diagnostics_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Quality diagnostics");
  ImGui::Separator();
  const auto& d = c.quality_diagnostics;
  if (!d.available) {
    ImGui::TextDisabled(
        "Quality diagnostics unavailable (bundle has no quality_summary.yaml).");
    return;
  }

  if (ImGui::BeginTable("quality_diagnostics", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    if (d.view_count) {
      draw_size_row("calibrated_view_count",
                    static_cast<std::size_t>(*d.view_count), true);
    }
    if (d.total_observation_count) {
      draw_size_row("total_observation_count",
                    static_cast<std::size_t>(*d.total_observation_count), true);
    }
    draw_double_row("overall_rmse_px", d.overall_rmse_px.value_or(0.0),
                    d.overall_rmse_px.has_value());
    draw_double_row("median_view_rmse_px", d.median_view_rmse_px.value_or(0.0),
                    d.median_view_rmse_px.has_value());
    draw_double_row("p95_view_rmse_px", d.p95_view_rmse_px.value_or(0.0),
                    d.p95_view_rmse_px.has_value());
    draw_double_row("max_view_rmse_px", d.max_view_rmse_px.value_or(0.0),
                    d.max_view_rmse_px.has_value());
    if (d.outlier_candidate_count) {
      draw_size_row("outlier_candidate_count",
                    static_cast<std::size_t>(*d.outlier_candidate_count), true);
    }
    draw_double_row("outlier_threshold_px", d.outlier_threshold_px.value_or(0.0),
                    d.outlier_threshold_px.has_value());
    ImGui::EndTable();
  }
  if (!d.outlier_method.empty()) {
    ImGui::TextDisabled("Outlier candidates (%s) are informational only; "
                        "no views were removed.",
                        d.outlier_method.c_str());
  } else {
    ImGui::TextDisabled(
        "Outlier candidates are informational only; no views were removed.");
  }

  ImGui::Spacing();
  ImGui::TextUnformatted("Worst views by per-view RMS");
  if (d.worst_views.empty()) {
    ImGui::TextDisabled("No per-view diagnostics available.");
    return;
  }
  if (ImGui::BeginTable("quality_diag_worst_views", 7,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f,
                               bounded_table_height(d.worst_views.size())))) {
    ImGui::TableSetupColumn("rank");
    ImGui::TableSetupColumn("view_index");
    ImGui::TableSetupColumn("frame_path", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("point_count");
    ImGui::TableSetupColumn("rmse_px");
    ImGui::TableSetupColumn("max_error_px");
    ImGui::TableSetupColumn("outlier_candidate");
    ImGui::TableHeadersRow();
    for (const auto& v : d.worst_views) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      if (v.worst_rank) {
        ImGui::Text("%d", *v.worst_rank);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(1);
      if (v.view_index) {
        ImGui::Text("%d", *v.view_index);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(2);
      if (v.frame_path.empty()) {
        ImGui::TextUnformatted("n/a");
      } else {
        draw_value_ellipsized(v.frame_path.c_str());
      }
      ImGui::TableSetColumnIndex(3);
      if (v.point_count) {
        ImGui::Text("%d", *v.point_count);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(4);
      if (v.rmse_px) {
        ImGui::Text("%.4f", *v.rmse_px);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(5);
      if (v.max_error_px) {
        ImGui::Text("%.4f", *v.max_error_px);
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(6);
      if (v.outlier_candidate) {
        ImGui::TextUnformatted(*v.outlier_candidate ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
    }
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
                            ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f, bounded_table_height(top.size())))) {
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

enum class ReprojViewCol : ImGuiID {
  ViewIndex  = 1,
  FramePath  = 2,
  Timestamp  = 3,
  PoseOk     = 4,
  PointCount = 5,
  RmsePx     = 6,
  MeanError  = 7,
  MaxError   = 8,
};

struct ReprojectionViewsUiState {
  char frame_path_filter[256]{};
  char max_error_min[32]{};
  char rmse_min[32]{};
  bool pose_fail_only{false};
  bool max_error_filter_invalid{false};
  bool rmse_filter_invalid{false};
  int  selected_view{-1};
};

ReprojectionViewsUiState& reproj_views_ui() {
  static ReprojectionViewsUiState state;
  return state;
}

CameraViewSortColumn column_from_imgui_id(ImGuiID id) {
  switch (static_cast<ReprojViewCol>(id)) {
    case ReprojViewCol::ViewIndex:
      return CameraViewSortColumn::ViewIndex;
    case ReprojViewCol::FramePath:
      return CameraViewSortColumn::FramePath;
    case ReprojViewCol::PoseOk:
      return CameraViewSortColumn::PoseOk;
    case ReprojViewCol::PointCount:
      return CameraViewSortColumn::PointCount;
    case ReprojViewCol::RmsePx:
      return CameraViewSortColumn::RmsePx;
    case ReprojViewCol::MeanError:
      return CameraViewSortColumn::MeanErrorPx;
    case ReprojViewCol::MaxError:
    default:
      return CameraViewSortColumn::MaxErrorPx;
  }
}

void apply_table_sort(const CameraArtifactSummary& camera,
                      std::vector<std::size_t>* indices,
                      ImGuiTableSortSpecs* specs) {
  if (!specs || specs->SpecsCount == 0) {
    sort_view_indices(camera.views, indices, CameraViewSortColumn::MaxErrorPx,
                      false);
    return;
  }
  for (int i = specs->SpecsCount - 1; i >= 0; --i) {
    const ImGuiTableColumnSortSpecs& s = specs->Specs[i];
    const bool ascending =
        (s.SortDirection == ImGuiSortDirection_Ascending);
    sort_view_indices(camera.views, indices,
                      column_from_imgui_id(s.ColumnUserID), ascending);
  }
}

ImU32 row_highlight_color(ViewRowHighlight level) {
  switch (level) {
    case ViewRowHighlight::Severe:
      return IM_COL32(120, 40, 40, 90);
    case ViewRowHighlight::Warning:
      return IM_COL32(110, 90, 30, 80);
    default:
      return 0;
  }
}

void draw_warnings_cell(const CameraReprojectionViewSummary& v) {
  if (v.warnings.empty()) {
    ImGui::TextUnformatted("0");
    return;
  }
  ImGui::Text("%zu", v.warnings.size());
  if (ImGui::IsItemHovered()) {
    ImGui::BeginTooltip();
    for (const auto& w : v.warnings) {
      ImGui::TextUnformatted(w.c_str());
    }
    ImGui::EndTooltip();
  }
}

void draw_reprojection_views_section(const CameraArtifactSummary& c) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Reprojection views");
  ImGui::Separator();
  ImGui::TextDisabled(
      "Select a view, then use it in Image overlay (Use selected view for overlay).");
  ImGui::TextDisabled(
      "Row highlighting is visual-only (does not affect calibration).");

  if (c.views.empty()) {
    ImGui::TextDisabled("No reprojection views available.");
    return;
  }

  auto& ui = reproj_views_ui();
  ImGui::TextUnformatted("Frame path contains");
  ImGui::SetNextItemWidth(280.0f);
  ImGui::InputText("##frame_path_filter", ui.frame_path_filter,
                   sizeof(ui.frame_path_filter));

  ImGui::TextUnformatted("max_error_px >=");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputText("##max_error_filter", ui.max_error_min,
                   sizeof(ui.max_error_min));
  ImGui::SameLine();
  ImGui::TextUnformatted("rmse_px >=");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputText("##rmse_filter", ui.rmse_min, sizeof(ui.rmse_min));
  ImGui::Checkbox("pose_ok=false only", &ui.pose_fail_only);

  CameraViewTableFilters filters;
  filters.frame_path_contains = ui.frame_path_filter;
  filters.pose_fail_only      = ui.pose_fail_only;

  ui.max_error_filter_invalid = false;
  if (ui.max_error_min[0] != '\0') {
    const auto threshold = parse_optional_threshold(ui.max_error_min);
    if (!threshold) {
      ui.max_error_filter_invalid = true;
    } else {
      filters.max_error_min = threshold;
    }
  }
  ui.rmse_filter_invalid = false;
  if (ui.rmse_min[0] != '\0') {
    const auto threshold = parse_optional_threshold(ui.rmse_min);
    if (!threshold) {
      ui.rmse_filter_invalid = true;
    } else {
      filters.rmse_min = threshold;
    }
  }
  if (ui.max_error_filter_invalid || ui.rmse_filter_invalid) {
    ImGui::TextDisabled("Invalid numeric threshold ignored.");
  }

  std::vector<std::size_t> indices = filtered_view_indices(c.views, filters);
  const std::size_t shown = indices.size();
  const std::size_t total = c.views.size();
  ImGui::Text("Showing %zu / %zu views", shown, total);

  const ImGuiTableFlags table_flags =
      ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
      ImGuiTableFlags_ScrollY | ImGuiTableFlags_Sortable |
      ImGuiTableFlags_SortMulti | ImGuiTableFlags_ScrollX;

  if (!ImGui::BeginTable("reprojection_views", 10, table_flags,
                         ImVec2(0.0f, 360.0f))) {
    return;
  }

  ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_NoSort);
  ImGui::TableSetupColumn("view_index", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::ViewIndex));
  ImGui::TableSetupColumn("frame_path", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::FramePath));
  ImGui::TableSetupColumn("timestamp_ns", ImGuiTableColumnFlags_NoSort, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::Timestamp));
  ImGui::TableSetupColumn("pose_ok", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::PoseOk));
  ImGui::TableSetupColumn("point_count", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::PointCount));
  ImGui::TableSetupColumn("rmse_px", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::RmsePx));
  ImGui::TableSetupColumn("mean_error_px", ImGuiTableColumnFlags_None, 0.0f,
                          static_cast<ImGuiID>(ReprojViewCol::MeanError));
  ImGui::TableSetupColumn(
      "max_error_px",
      ImGuiTableColumnFlags_PreferSortDescending | ImGuiTableColumnFlags_DefaultSort,
      0.0f, static_cast<ImGuiID>(ReprojViewCol::MaxError));
  ImGui::TableSetupColumn("warnings", ImGuiTableColumnFlags_NoSort);
  ImGui::TableHeadersRow();

  if (ImGuiTableSortSpecs* sort_specs = ImGui::TableGetSortSpecs()) {
    if (sort_specs->SpecsDirty) {
      apply_table_sort(c, &indices, sort_specs);
      sort_specs->SpecsDirty = false;
    }
  } else {
    sort_view_indices(c.views, &indices, CameraViewSortColumn::MaxErrorPx,
                      false);
  }

  std::size_t row_num = 0;
  for (const std::size_t idx : indices) {
    const auto& v = c.views[idx];
    const ViewRowHighlight highlight = reprojection_view_row_highlight(v);
    const ImU32 bg = row_highlight_color(highlight);
    if (bg != 0) {
      ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, bg);
    }
    if (ui.selected_view == static_cast<int>(idx)) {
      ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0,
                              IM_COL32(70, 100, 160, 120));
    }
    ImGui::TableNextRow();
    ImGui::TableSetColumnIndex(0);
    const bool row_selected = ui.selected_view == static_cast<int>(idx);
    if (ImGui::Selectable(std::to_string(++row_num).c_str(), row_selected,
                          ImGuiSelectableFlags_SpanAllColumns)) {
      ui.selected_view = static_cast<int>(idx);
    }
    ImGui::TableSetColumnIndex(1);
    ImGui::Text("%zu", v.view_index);
    ImGui::TableSetColumnIndex(2);
    ImGui::TextUnformatted(v.frame_path.empty() ? "n/a" : v.frame_path.c_str());
    ImGui::TableSetColumnIndex(3);
    if (v.timestamp_ns) {
      ImGui::Text("%lld", static_cast<long long>(*v.timestamp_ns));
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(4);
    if (v.has_pose_ok) {
      ImGui::TextUnformatted(v.pose_ok ? "true" : "false");
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(5);
    if (v.has_point_count) {
      ImGui::Text("%zu", v.point_count);
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(6);
    if (v.has_rmse_px) {
      ImGui::Text("%.4f", v.rmse_px);
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(7);
    if (v.has_mean_error_px) {
      ImGui::Text("%.4f", v.mean_error_px);
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(8);
    if (v.has_max_error_px) {
      ImGui::Text("%.4f", v.max_error_px);
    } else {
      ImGui::TextUnformatted("n/a");
    }
    ImGui::TableSetColumnIndex(9);
    draw_warnings_cell(v);
  }

  ImGui::EndTable();
}

}  // namespace

struct TargetObservationsUiState {
  char path_input[512]{
      "examples/artifacts/camera_target_observations_minimal/"
      "target_observations.yaml"};
  CameraTargetObservations loaded{};
  bool                   has_loaded{false};
  int                    selected_frame{0};
};

enum class CameraResidualLoadSource { None, AutoLoaded, Manual };

enum class CalibrationReportLoadSource { None, AutoLoaded, Manual };

struct CalibrationReportUiState {
  char path_input[512]{
      "examples/artifacts/camera_report_minimal/calibration_report.md"};
  CameraCalibrationMarkdownReport loaded{};
  bool                              has_loaded{false};
  CalibrationReportLoadSource       load_source{CalibrationReportLoadSource::None};
  CalibrationReportDiscoverySource  discovery_source{
      CalibrationReportDiscoverySource::NotFound};
  std::string artifact_status{"Calibration report: not loaded"};
  std::string load_status;
};

struct ResidualOverlayUiState {
  char path_input[512]{
      "examples/artifacts/camera_residuals_minimal/reprojection_residuals.yaml"};
  CameraReprojectionResiduals loaded{};
  bool                         has_loaded{false};
  CameraResidualLoadSource     load_source{CameraResidualLoadSource::None};
  ResidualArtifactDiscoverySource discovery_source{
      ResidualArtifactDiscoverySource::NotFound};
  std::string                  artifact_status{
      "Residual artifact: not loaded"};
  std::string                  load_status;
  CameraResidualAssociationResult last_association{};
  bool                         has_association{false};
};

struct ImageOverlayUiState {
  char image_dir_input[512]{
      "examples/artifacts/camera_overlay_minimal/images"};
  std::filesystem::path            image_directory;
  bool                             has_image_directory{false};
  LoadedCameraImage                loaded_image{};
  ResolvedCameraImagePath          last_resolve{};
  std::string                      load_status;
  bool                             show_corners{true};
  bool                             show_corner_ids{false};
  float                            marker_radius{3.0f};
  CameraOverlayDrawStats           overlay_stats{};
  CameraResidualOverlayDrawStats   residual_overlay_stats{};
  std::string                      residual_overlay_block_reason;
  bool                             show_residual_overlay{false};
  bool                             show_projected_points{true};
  bool                             show_residual_vectors{true};
  bool                             color_by_residual_norm{true};
  float                            vector_scale{1.0f};
  float                            warning_threshold_px{2.0f};
  float                            severe_threshold_px{5.0f};
  float                            residual_observed_radius{3.0f};
  float                            residual_projected_radius{3.0f};
  float                            residual_vector_thickness{1.5f};
  CameraOverlayAssociationResult   last_association{};
  bool                             has_association{false};
};

TargetObservationsUiState& target_obs_ui() {
  static TargetObservationsUiState state;
  return state;
}

ImageOverlayUiState& image_overlay_ui() {
  static ImageOverlayUiState state;
  return state;
}

ResidualOverlayUiState& residual_overlay_ui() {
  static ResidualOverlayUiState state;
  return state;
}

CalibrationReportUiState& calibration_report_ui() {
  static CalibrationReportUiState state;
  return state;
}

void autoload_camera_calibration_report_for_bundle(
    const LoadedArtifactBundle& bundle) {
  auto& rep_ui = calibration_report_ui();

  if (bundle.type != ArtifactBundleType::CameraCalibrate) {
    if (rep_ui.load_source == CalibrationReportLoadSource::AutoLoaded) {
      rep_ui.has_loaded      = false;
      rep_ui.load_source     = CalibrationReportLoadSource::None;
      rep_ui.artifact_status = "Calibration report: not applicable (non-camera bundle)";
      rep_ui.load_status.clear();
    }
    return;
  }

  const auto discovery = find_calibration_report_path_for_bundle(bundle);
  if (discovery.source == CalibrationReportDiscoverySource::NotFound) {
    if (rep_ui.load_source != CalibrationReportLoadSource::Manual) {
      rep_ui.has_loaded         = false;
      rep_ui.load_source        = CalibrationReportLoadSource::None;
      rep_ui.discovery_source   = CalibrationReportDiscoverySource::NotFound;
      rep_ui.artifact_status    = "Calibration report: not found in bundle";
      rep_ui.load_status.clear();
    }
    return;
  }

  const std::string path_str = discovery.path.string();
  if (path_str.size() >= sizeof(rep_ui.path_input)) {
    rep_ui.has_loaded      = false;
    rep_ui.load_source     = CalibrationReportLoadSource::None;
    rep_ui.artifact_status = "Calibration report: load failed (path too long)";
    rep_ui.load_status     = "load failed";
    return;
  }

  std::snprintf(rep_ui.path_input, sizeof(rep_ui.path_input), "%s",
                path_str.c_str());
  rep_ui.loaded           = load_camera_calibration_report(discovery.path);
  rep_ui.has_loaded       = true;
  rep_ui.discovery_source = discovery.source;

  if (camera_calibration_report_load_ok(rep_ui.loaded)) {
    rep_ui.load_source = CalibrationReportLoadSource::AutoLoaded;
    if (discovery.source == CalibrationReportDiscoverySource::ArtifactIndex) {
      rep_ui.artifact_status = "Calibration report: auto-loaded";
    } else {
      rep_ui.artifact_status =
          "Calibration report: auto-loaded (directory fallback)";
    }
    rep_ui.load_status = "auto-loaded";
  } else {
    rep_ui.load_source     = CalibrationReportLoadSource::None;
    rep_ui.artifact_status = "Calibration report: load failed";
    rep_ui.load_status     = rep_ui.loaded.errors.empty()
                                 ? "load failed"
                                 : rep_ui.loaded.errors.front();
  }
}

void autoload_camera_residuals_for_bundle(const LoadedArtifactBundle& bundle) {
  auto& res_ui = residual_overlay_ui();

  if (bundle.type != ArtifactBundleType::CameraCalibrate) {
    if (res_ui.load_source == CameraResidualLoadSource::AutoLoaded) {
      res_ui.has_loaded  = false;
      res_ui.load_source = CameraResidualLoadSource::None;
      res_ui.artifact_status = "Residual artifact: not applicable (non-camera bundle)";
      res_ui.load_status.clear();
    }
    return;
  }

  const auto discovery = find_residual_artifact_path_for_bundle(bundle);
  if (discovery.source == ResidualArtifactDiscoverySource::NotFound) {
    if (res_ui.load_source != CameraResidualLoadSource::Manual) {
      res_ui.has_loaded        = false;
      res_ui.load_source       = CameraResidualLoadSource::None;
      res_ui.discovery_source  = ResidualArtifactDiscoverySource::NotFound;
      res_ui.artifact_status   = "Residual artifact: not found in bundle";
      res_ui.load_status.clear();
    }
    return;
  }

  const std::string path_str = discovery.path.string();
  if (path_str.size() >= sizeof(res_ui.path_input)) {
    res_ui.has_loaded      = false;
    res_ui.load_source     = CameraResidualLoadSource::None;
    res_ui.artifact_status = "Residual artifact: load failed (path too long)";
    res_ui.load_status     = "load failed";
    return;
  }

  std::snprintf(res_ui.path_input, sizeof(res_ui.path_input), "%s",
                path_str.c_str());
  res_ui.loaded            = load_camera_reprojection_residuals(discovery.path);
  res_ui.has_loaded        = true;
  res_ui.discovery_source  = discovery.source;

  if (camera_residuals_load_ok(res_ui.loaded)) {
    res_ui.load_source = CameraResidualLoadSource::AutoLoaded;
    if (discovery.source == ResidualArtifactDiscoverySource::ArtifactIndex) {
      res_ui.artifact_status = "Residual artifact: auto-loaded";
    } else {
      res_ui.artifact_status =
          "Residual artifact: auto-loaded (directory fallback)";
    }
    res_ui.load_status = "auto-loaded";
  } else {
    res_ui.load_source     = CameraResidualLoadSource::None;
    res_ui.artifact_status = "Residual artifact: load failed";
    res_ui.load_status     = "load failed";
  }
}

void draw_target_observations_summary(const CameraTargetObservations& doc) {
  if (ImGui::BeginTable("target_obs_summary", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("schema", doc.schema.empty() ? "n/a" : doc.schema.c_str());
    draw_scalar_row("sensor_id",
                    doc.sensor_id.empty() ? "n/a" : doc.sensor_id.c_str());
    draw_scalar_row("detector_name",
                    doc.detector_name.empty() ? "n/a" : doc.detector_name.c_str());
    draw_scalar_row("target_type",
                    doc.target_type.empty() ? "n/a" : doc.target_type.c_str());
    draw_size_row("frame_count", doc.frame_count, true);
    draw_size_row("successful_frame_count", doc.successful_frame_count, true);
    draw_size_row("failed_frame_count", doc.failed_frame_count, true);
    draw_size_row("observation_count", doc.observation_count, true);
    draw_size_row("loaded_frames", doc.frames.size(), true);
    draw_size_row("total_corners", total_corner_count(doc), true);
    ImGui::EndTable();
  }
  if (!doc.warnings.empty()) {
    draw_string_list("warnings:", doc.warnings);
  }
  if (!doc.errors.empty()) {
    draw_string_list("errors:", doc.errors);
  }
}

void draw_observation_frames_table(TargetObservationsUiState& ui) {
  const auto& doc = ui.loaded;
  if (doc.frames.empty()) {
    return;
  }
  ImGui::TextUnformatted("Observation frames");
  if (ImGui::BeginTable("obs_frames", 6,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f, 140.0f))) {
    ImGui::TableSetupColumn("frame_index");
    ImGui::TableSetupColumn("frame_path");
    ImGui::TableSetupColumn("timestamp_ns");
    ImGui::TableSetupColumn("success");
    ImGui::TableSetupColumn("corner_count");
    ImGui::TableSetupColumn("warnings");
    ImGui::TableHeadersRow();
    for (int i = 0; i < static_cast<int>(doc.frames.size()); ++i) {
      const auto& f = doc.frames[static_cast<std::size_t>(i)];
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      if (ImGui::Selectable(std::to_string(f.frame_index).c_str(),
                            ui.selected_frame == i,
                            ImGuiSelectableFlags_SpanAllColumns)) {
        ui.selected_frame = i;
      }
      ImGui::TableSetColumnIndex(1);
      ImGui::TextUnformatted(
          f.frame_path.empty() ? "n/a" : f.frame_path.c_str());
      ImGui::TableSetColumnIndex(2);
      if (f.timestamp_ns) {
        ImGui::Text("%lld", static_cast<long long>(*f.timestamp_ns));
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(3);
      if (f.has_success) {
        ImGui::TextUnformatted(f.success ? "true" : "false");
      } else {
        ImGui::TextUnformatted("n/a");
      }
      ImGui::TableSetColumnIndex(4);
      if (f.has_corner_count) {
        ImGui::Text("%zu", f.corner_count);
      } else {
        ImGui::Text("%zu", f.corners.size());
      }
      ImGui::TableSetColumnIndex(5);
      ImGui::Text("%zu", f.warnings.size());
    }
    ImGui::EndTable();
  }
}

void draw_corner_preview(const CameraObservationFrame& frame) {
  ImGui::TextUnformatted("Corner preview (first 10)");
  const std::size_t n = std::min<std::size_t>(10, frame.corners.size());
  if (n == 0) {
    ImGui::TextDisabled("  (no corners)");
    return;
  }
  if (ImGui::BeginTable("corner_preview", 5,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("id");
    ImGui::TableSetupColumn("row");
    ImGui::TableSetupColumn("col");
    ImGui::TableSetupColumn("image_x");
    ImGui::TableSetupColumn("image_y");
    ImGui::TableHeadersRow();
    for (std::size_t i = 0; i < n; ++i) {
      const auto& c = frame.corners[i];
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::Text("%d", c.id);
      ImGui::TableSetColumnIndex(1);
      ImGui::Text("%d", c.row);
      ImGui::TableSetColumnIndex(2);
      ImGui::Text("%d", c.col);
      ImGui::TableSetColumnIndex(3);
      ImGui::Text("%.2f", c.image_x);
      ImGui::TableSetColumnIndex(4);
      ImGui::Text("%.2f", c.image_y);
    }
    ImGui::EndTable();
  }
}

ImVec2 compute_image_preview_display_size(const LoadedCameraImage& img) {
  const float avail_w = ImGui::GetContentRegionAvail().x;
  const float max_h   = 320.0f;
  float scale         = 1.0f;
  if (img.width > 0 && img.height > 0) {
    const float sx = avail_w > 0 ? avail_w / static_cast<float>(img.width) : 1.0f;
    const float sy = max_h / static_cast<float>(img.height);
    scale          = std::min({sx, sy, 1.0f});
  }
  return ImVec2(static_cast<float>(img.width) * scale,
                static_cast<float>(img.height) * scale);
}

const CameraReprojectionViewSummary* selected_reprojection_view(
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  if (reproj_views == nullptr || reproj_views->empty()) {
    return nullptr;
  }
  const int sel = reproj_views_ui().selected_view;
  if (sel < 0 || sel >= static_cast<int>(reproj_views->size())) {
    return nullptr;
  }
  return &(*reproj_views)[static_cast<std::size_t>(sel)];
}

bool load_image_for_selected_frame(TargetObservationsUiState& obs_ui,
                                   ImageOverlayUiState&       img_ui) {
  if (!img_ui.has_image_directory) {
    img_ui.load_status = "Image directory is not set";
    return false;
  }
  if (obs_ui.selected_frame < 0 ||
      obs_ui.selected_frame >= static_cast<int>(obs_ui.loaded.frames.size())) {
    img_ui.load_status = "select an observation frame";
    return false;
  }

  const auto& frame =
      obs_ui.loaded.frames[static_cast<std::size_t>(obs_ui.selected_frame)];
  img_ui.last_resolve =
      resolve_camera_image_path(img_ui.image_directory, frame.frame_path);
  if (!img_ui.last_resolve.ok) {
    img_ui.load_status = img_ui.last_resolve.error;
    return false;
  }

  release_camera_image_texture(img_ui.loaded_image);
  img_ui.loaded_image =
      load_camera_image_to_texture(img_ui.image_directory, frame.frame_path);
  if (img_ui.loaded_image.texture_valid) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "loaded %dx%d (%d ch)",
                  img_ui.loaded_image.width, img_ui.loaded_image.height,
                  img_ui.loaded_image.channels);
    img_ui.load_status = buf;
    return true;
  }

  img_ui.load_status = img_ui.loaded_image.error.empty() ? "image load failed"
                                                         : img_ui.loaded_image.error;
  return false;
}

void sync_selected_reprojection_view_for_overlay(
    const CameraReprojectionViewSummary& view, TargetObservationsUiState& obs_ui,
    ImageOverlayUiState& img_ui) {
  if (!obs_ui.has_loaded) {
    img_ui.load_status = "Load target_observations.yaml first";
    workbench_set_status("Overlay sync: load target observations first");
    return;
  }
  if (!target_observations_load_ok(obs_ui.loaded)) {
    img_ui.load_status = "target observations load failed";
    workbench_set_status("Overlay sync: target observations invalid");
    return;
  }

  img_ui.last_association =
      match_reprojection_view_to_observation(view, obs_ui.loaded);
  img_ui.has_association = true;

  if (img_ui.last_association.observation_index) {
    obs_ui.selected_frame =
        static_cast<int>(*img_ui.last_association.observation_index);
    const auto& frame = obs_ui.loaded.frames[*img_ui.last_association
                                                  .observation_index];
    if (img_ui.has_image_directory) {
      img_ui.last_resolve =
          resolve_camera_image_path(img_ui.image_directory, frame.frame_path);
    }
    img_ui.load_status =
        "synced observation frame; click Load selected image to preview";
    workbench_set_status("Overlay sync: matched observation frame");
  } else {
    img_ui.load_status = "no matching observation frame for selected view";
    workbench_set_status("Overlay sync: no match");
  }
}

void sync_and_load_selected_reprojection_view(
    const CameraReprojectionViewSummary& view, TargetObservationsUiState& obs_ui,
    ImageOverlayUiState& img_ui) {
  sync_selected_reprojection_view_for_overlay(view, obs_ui, img_ui);
  if (!img_ui.has_association || !img_ui.last_association.observation_index) {
    return;
  }
  if (!img_ui.has_image_directory) {
    img_ui.load_status =
        "Image directory is not set; observation frame selected";
    workbench_set_status("Overlay: synced frame; set image directory to load");
    return;
  }
  if (load_image_for_selected_frame(obs_ui, img_ui)) {
    workbench_set_status("Overlay: synced and loaded image");
  } else {
    workbench_set_status("Overlay: sync ok, image load failed");
  }
}

CameraOverlaySessionInputs gather_overlay_session_inputs(
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  const auto& obs_ui = target_obs_ui();
  const auto& img_ui = image_overlay_ui();
  const auto& res_ui = residual_overlay_ui();

  CameraOverlaySessionInputs in;
  in.has_camera_bundle = workbench_has_loaded_camera_bundle();
  in.target_observations_ok =
      obs_ui.has_loaded && target_observations_load_ok(obs_ui.loaded);
  in.has_image_directory = img_ui.has_image_directory;
  in.residual_artifact_ok =
      res_ui.has_loaded && camera_residuals_load_ok(res_ui.loaded);
  in.residual_load_failed =
      res_ui.has_loaded && !in.residual_artifact_ok &&
      res_ui.artifact_status.find("load failed") != std::string::npos;
  in.residual_optional_missing =
      !in.residual_artifact_ok && !in.residual_load_failed &&
      res_ui.artifact_status.find("not found in bundle") != std::string::npos;

  const CameraReprojectionViewSummary* selected_view =
      selected_reprojection_view(reproj_views);
  in.has_selected_reprojection_view = (selected_view != nullptr);
  in.has_selected_observation_frame =
      in.target_observations_ok && obs_ui.selected_frame >= 0 &&
      obs_ui.selected_frame < static_cast<int>(obs_ui.loaded.frames.size());
  in.has_loaded_image = img_ui.loaded_image.texture_valid;

  if (in.residual_artifact_ok && selected_view != nullptr) {
    const auto assoc =
        match_reprojection_view_to_residual_view(*selected_view, res_ui.loaded);
    in.has_residual_view_match = static_cast<bool>(assoc.residual_view_index);
  }

  return in;
}

void draw_overlay_session_block(
    const CameraOverlaySessionStatus& session) {
  ImGui::TextUnformatted("Overlay session");
  if (ImGui::BeginTable("overlay_session", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    auto row = [&](const char* label, const char* value) {
      draw_scalar_row(label, value);
    };
    row("Camera bundle",
        session.has_camera_bundle ? "loaded" : "missing");
    row("Target observations",
        session.has_target_observations ? "loaded" : "missing");
    row("Image directory",
        session.has_image_directory ? "set" : "missing");
    if (session.has_residual_artifact) {
      row("Residual artifact", "loaded");
    } else if (!session.warnings.empty()) {
      bool load_failed = false;
      bool not_found   = false;
      for (const auto& w : session.warnings) {
        if (w.find("load failed") != std::string::npos) {
          load_failed = true;
        }
        if (w.find("not in bundle") != std::string::npos) {
          not_found = true;
        }
      }
      if (load_failed) {
        row("Residual artifact", "load failed");
      } else if (not_found) {
        row("Residual artifact", "optional missing");
      } else {
        row("Residual artifact", "missing");
      }
    } else {
      row("Residual artifact", "optional missing");
    }
    row("Selected reprojection view",
        session.has_selected_reprojection_view ? "selected" : "missing");
    row("Selected observation frame",
        session.has_selected_observation_frame ? "selected" : "missing");
    row("Loaded image", session.has_loaded_image ? "loaded" : "missing");
    row("Current readiness",
        camera_overlay_session_readiness_label(session.readiness));
    ImGui::EndTable();
  }

  draw_string_list("Missing inputs", session.missing_inputs);
  draw_string_list("Warnings", session.warnings);

  const std::string next = camera_overlay_session_next_action(session);
  if (!next.empty()) {
    ImGui::TextUnformatted("Next:");
    ImGui::SameLine();
    ImGui::TextWrapped("%s", next.c_str());
  }
}

int find_reprojection_view_index_by_basename(
    const std::vector<CameraReprojectionViewSummary>& views,
    const char* basename_substr) {
  for (std::size_t i = 0; i < views.size(); ++i) {
    const std::string key = frame_path_basename_key(views[i].frame_path);
    if (key.find(basename_substr) != std::string::npos) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int find_reprojection_view_for_session(
    const std::vector<CameraReprojectionViewSummary>& views,
    const CameraGuiSessionSelectedReprojection&       sel) {
  if (!sel.frame_path.empty()) {
    const std::string want = frame_path_basename_key(sel.frame_path);
    for (std::size_t i = 0; i < views.size(); ++i) {
      if (frame_path_basename_key(views[i].frame_path) == want) {
        return static_cast<int>(i);
      }
    }
    for (std::size_t i = 0; i < views.size(); ++i) {
      if (views[i].frame_path.find(sel.frame_path) != std::string::npos) {
        return static_cast<int>(i);
      }
    }
  }
  if (sel.view_index && *sel.view_index < views.size()) {
    return static_cast<int>(*sel.view_index);
  }
  return -1;
}

void apply_overlay_preferences(const CameraGuiSessionOverlay& overlay) {
  auto& img_ui = image_overlay_ui();
  img_ui.show_corners            = overlay.show_detected_corners;
  img_ui.show_corner_ids          = overlay.show_corner_ids;
  img_ui.marker_radius            = overlay.marker_radius;
  img_ui.show_residual_overlay    = overlay.show_residual_overlay;
  img_ui.show_projected_points    = overlay.show_projected_points;
  img_ui.show_residual_vectors    = overlay.show_residual_vectors;
  img_ui.color_by_residual_norm    = overlay.color_by_residual_norm;
  img_ui.vector_scale             = overlay.vector_scale;
  img_ui.warning_threshold_px     = overlay.warning_threshold_px;
  img_ui.severe_threshold_px      = overlay.severe_threshold_px;
  img_ui.residual_observed_radius = overlay.residual_observed_radius;
  img_ui.residual_projected_radius = overlay.residual_projected_radius;
  img_ui.residual_vector_thickness = overlay.residual_vector_thickness;
}

void populate_camera_gui_session_state(
    CameraGuiSession*                                 camera,
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  if (camera == nullptr) {
    return;
  }

  const auto& obs_ui = target_obs_ui();
  if (obs_ui.path_input[0] != '\0') {
    camera->target_observations.path = obs_ui.path_input;
  }

  const auto& img_ui = image_overlay_ui();
  if (img_ui.image_dir_input[0] != '\0') {
    camera->image_dir.path = img_ui.image_dir_input;
  }

  const auto& res_ui = residual_overlay_ui();
  if (res_ui.path_input[0] != '\0') {
    camera->residual_artifact = GuiSessionPathRef{res_ui.path_input};
  }

  const auto& rep_ui = calibration_report_ui();
  if (rep_ui.path_input[0] != '\0') {
    camera->calibration_report = GuiSessionPathRef{rep_ui.path_input};
  }

  camera->overlay.show_detected_corners     = img_ui.show_corners;
  camera->overlay.show_corner_ids             = img_ui.show_corner_ids;
  camera->overlay.marker_radius               = img_ui.marker_radius;
  camera->overlay.show_residual_overlay       = img_ui.show_residual_overlay;
  camera->overlay.show_projected_points       = img_ui.show_projected_points;
  camera->overlay.show_residual_vectors       = img_ui.show_residual_vectors;
  camera->overlay.color_by_residual_norm       = img_ui.color_by_residual_norm;
  camera->overlay.vector_scale                = img_ui.vector_scale;
  camera->overlay.warning_threshold_px        = img_ui.warning_threshold_px;
  camera->overlay.severe_threshold_px         = img_ui.severe_threshold_px;
  camera->overlay.residual_observed_radius    = img_ui.residual_observed_radius;
  camera->overlay.residual_projected_radius   = img_ui.residual_projected_radius;
  camera->overlay.residual_vector_thickness   = img_ui.residual_vector_thickness;

  const CameraReprojectionViewSummary* selected =
      selected_reprojection_view(reproj_views);
  if (selected != nullptr) {
    camera->selected_reprojection.view_index = selected->view_index;
    camera->selected_reprojection.frame_path = selected->frame_path;
    if (selected->timestamp_ns) {
      camera->selected_reprojection.timestamp_ns = *selected->timestamp_ns;
    }
  }
}

bool apply_camera_calibration_review_session(
    const LoadedGuiSessionDocument&                   session,
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  if (!gui_session_load_ok(session) || !session.document.camera) {
    return false;
  }

  workbench_load_artifact_directory(
      session.resolved_artifact_bundle_dir.string().c_str());

  auto& obs_ui = target_obs_ui();
  auto& img_ui = image_overlay_ui();
  auto& res_ui = residual_overlay_ui();
  auto& rep_ui = calibration_report_ui();

  if (session.document.camera->guided) {
    if (auto* guided = get_guided_camera_workflow()) {
      *guided = *session.document.camera->guided;
      apply_guided_camera_data_source(guided->data_source_type,
                                      guided->raw_dataset_path);
    }
  }

  if (session.resolved_target_observations) {
    const std::string path = session.resolved_target_observations->string();
    if (path.size() < sizeof(obs_ui.path_input)) {
      std::snprintf(obs_ui.path_input, sizeof(obs_ui.path_input), "%s",
                    path.c_str());
      obs_ui.loaded     = load_camera_target_observations(obs_ui.path_input);
      obs_ui.has_loaded = true;
      obs_ui.selected_frame = 0;
    }
  }

  if (session.resolved_image_dir) {
    const std::string path = session.resolved_image_dir->string();
    if (path.size() < sizeof(img_ui.image_dir_input)) {
      std::snprintf(img_ui.image_dir_input, sizeof(img_ui.image_dir_input), "%s",
                    path.c_str());
      img_ui.image_directory     = *session.resolved_image_dir;
      img_ui.has_image_directory = true;
      img_ui.load_status         = "session: image directory set";
    }
  }

  if (session.resolved_residual_artifact) {
    const std::string path = session.resolved_residual_artifact->string();
    if (path.size() < sizeof(res_ui.path_input)) {
      std::snprintf(res_ui.path_input, sizeof(res_ui.path_input), "%s",
                    path.c_str());
      res_ui.loaded     = load_camera_reprojection_residuals(res_ui.path_input);
      res_ui.has_loaded = true;
      if (camera_residuals_load_ok(res_ui.loaded)) {
        res_ui.load_source     = CameraResidualLoadSource::Manual;
        res_ui.artifact_status = "Residual artifact: loaded from session";
        res_ui.load_status     = "session";
      } else {
        res_ui.load_source     = CameraResidualLoadSource::None;
        res_ui.artifact_status = "Residual artifact: load failed";
        res_ui.load_status     = "session load failed";
      }
    }
  }

  if (session.resolved_calibration_report) {
    const std::string path = session.resolved_calibration_report->string();
    if (path.size() < sizeof(rep_ui.path_input)) {
      std::snprintf(rep_ui.path_input, sizeof(rep_ui.path_input), "%s",
                    path.c_str());
      rep_ui.loaded     = load_camera_calibration_report(rep_ui.path_input);
      rep_ui.has_loaded = true;
      if (camera_calibration_report_load_ok(rep_ui.loaded)) {
        rep_ui.load_source     = CalibrationReportLoadSource::Manual;
        rep_ui.artifact_status = "Calibration report: loaded from session";
        rep_ui.load_status     = "session";
      } else {
        rep_ui.load_source     = CalibrationReportLoadSource::None;
        rep_ui.artifact_status = "Calibration report: load failed";
        rep_ui.load_status     = "session load failed";
      }
    }
  }

  if (session.overlay_block_present) {
    apply_overlay_preferences(session.overlay);
  }

  const std::vector<CameraReprojectionViewSummary>* views_ptr = reproj_views;
  if (views_ptr == nullptr) {
    views_ptr = workbench_camera_reprojection_views();
  }

  const auto& sel = session.document.camera->selected_reprojection;
  if (views_ptr != nullptr && !views_ptr->empty()) {
    const int idx = find_reprojection_view_for_session(*views_ptr, sel);
    if (idx >= 0) {
      reproj_views_ui().selected_view = idx;
      const auto& view = (*views_ptr)[static_cast<std::size_t>(idx)];
      if (target_observations_load_ok(obs_ui.loaded)) {
        sync_selected_reprojection_view_for_overlay(view, obs_ui, img_ui);
      }
      img_ui.load_status =
          "session: reprojection view selected; use Load selected view and load "
          "image";
    }
  }

  return true;
}

void load_sample_overlay_session(
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  workbench_load_artifact_directory(kCameraArtifactSamplePath);

  auto& obs_ui = target_obs_ui();
  std::snprintf(obs_ui.path_input, sizeof(obs_ui.path_input), "%s",
                "examples/artifacts/camera_target_observations_minimal/"
                "target_observations.yaml");
  obs_ui.loaded     = load_camera_target_observations(obs_ui.path_input);
  obs_ui.has_loaded = true;
  obs_ui.selected_frame = 0;

  auto& img_ui = image_overlay_ui();
  std::snprintf(img_ui.image_dir_input, sizeof(img_ui.image_dir_input), "%s",
                "examples/artifacts/camera_overlay_minimal/images");
  img_ui.image_directory     = std::filesystem::path(img_ui.image_dir_input);
  img_ui.has_image_directory = true;
  img_ui.has_association     = false;
  img_ui.load_status         = "sample overlay session: paths set";

  auto& res_ui = residual_overlay_ui();
  std::snprintf(res_ui.path_input, sizeof(res_ui.path_input), "%s",
                "examples/artifacts/camera_residuals_minimal/"
                "reprojection_residuals.yaml");
  res_ui.loaded     = load_camera_reprojection_residuals(res_ui.path_input);
  res_ui.has_loaded = true;
  if (camera_residuals_load_ok(res_ui.loaded)) {
    res_ui.load_source     = CameraResidualLoadSource::Manual;
    res_ui.artifact_status = "Residual artifact: manually loaded";
    res_ui.load_status     = "manually loaded (sample session)";
  } else {
    res_ui.load_source     = CameraResidualLoadSource::None;
    res_ui.artifact_status = "Residual artifact: load failed";
    res_ui.load_status     = "load failed";
  }

  if (reproj_views != nullptr && !reproj_views->empty()) {
    const int idx = find_reprojection_view_index_by_basename(*reproj_views, "frame_a");
    if (idx >= 0) {
      reproj_views_ui().selected_view = idx;
      const auto& view = (*reproj_views)[static_cast<std::size_t>(idx)];
      if (target_observations_load_ok(obs_ui.loaded)) {
        sync_selected_reprojection_view_for_overlay(view, obs_ui, img_ui);
      }
      img_ui.load_status =
          "sample session: frame_a selected; use Load selected view and load image";
    }
  }

  workbench_set_status("Sample overlay session loaded (image not auto-loaded)");
}

void draw_overlay_consistency_block(
    const OverlayConsistencyReport& report) {
  ImGui::TextUnformatted("Overlay consistency");
  if (ImGui::BeginTable("overlay_consistency", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row(
        "selected reprojection frame_path",
        report.reprojection_frame_path.empty() ? "n/a"
                                               : report.reprojection_frame_path.c_str());
    draw_scalar_row(
        "selected observation frame_path",
        report.observation_frame_path.empty() ? "n/a"
                                              : report.observation_frame_path.c_str());
    draw_scalar_row("loaded image path",
                    report.loaded_image_path.empty() ? "n/a"
                                                     : report.loaded_image_path.c_str());
    draw_scalar_row("match kind",
                    report.match_kind.empty() ? "n/a" : report.match_kind.c_str());
    draw_scalar_row("reprojection/observation basename match",
                    overlay_tristate_match_label(report.reproj_obs_basename));
    draw_scalar_row("observation/loaded image basename match",
                    overlay_tristate_match_label(report.obs_image_basename));
    draw_scalar_row("reprojection/loaded image basename match",
                    overlay_tristate_match_label(report.reproj_image_basename));
    draw_scalar_row("current overlay state",
                    overlay_workflow_state_label(report.state));
    ImGui::EndTable();
  }
  for (const auto& note : report.mismatch_notes) {
    ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%s", note.c_str());
  }
}

void draw_loaded_image_preview_with_overlay(
    const LoadedCameraImage& img, const CameraObservationFrame* frame,
    const CameraOverlayRenderOptions& corner_options,
    CameraOverlayDrawStats* corner_stats, const CameraViewResiduals* residual_view,
    const CameraResidualOverlayRenderOptions& residual_options,
    CameraResidualOverlayDrawStats* residual_stats) {
  if (!img.texture_valid || img.texture_id == 0) {
    return;
  }
  const ImVec2 display = compute_image_preview_display_size(img);
  ImGui::Image(static_cast<ImTextureID>(static_cast<std::uintptr_t>(img.texture_id)),
               display);
  const ImVec2 top_left     = ImGui::GetItemRectMin();
  const ImVec2 bottom_right = ImGui::GetItemRectMax();
  const OverlayDisplayPoint origin{top_left.x, top_left.y};
  const OverlayDisplaySize display_rect{bottom_right.x - top_left.x,
                                        bottom_right.y - top_left.y};
  ImDrawList* draw_list = ImGui::GetWindowDrawList();

  if (frame != nullptr && corner_stats != nullptr) {
    *corner_stats =
        draw_camera_corner_overlay(draw_list, origin, display_rect, img.width,
                                   img.height, *frame, corner_options);
  }
  if (residual_view != nullptr && residual_stats != nullptr) {
    *residual_stats = draw_camera_residual_overlay(
        draw_list, origin, display_rect, img.width, img.height, *residual_view,
        residual_options);
  }
}

const CameraViewResiduals* matched_residual_view_for_overlay(
    const CameraReprojectionViewSummary* selected_view) {
  if (selected_view == nullptr) {
    return nullptr;
  }
  auto& res_ui = residual_overlay_ui();
  if (!res_ui.has_loaded || !camera_residuals_load_ok(res_ui.loaded)) {
    return nullptr;
  }
  const auto assoc =
      match_reprojection_view_to_residual_view(*selected_view, res_ui.loaded);
  if (!assoc.residual_view_index) {
    return nullptr;
  }
  return &res_ui.loaded.views[*assoc.residual_view_index];
}

void update_residual_overlay_block_reason(
    ImageOverlayUiState& img_ui,
    const CameraReprojectionViewSummary* selected_view,
    bool image_loaded) {
  if (!img_ui.show_residual_overlay) {
    img_ui.residual_overlay_block_reason.clear();
    return;
  }
  auto& res_ui = residual_overlay_ui();
  if (!res_ui.has_loaded || !camera_residuals_load_ok(res_ui.loaded)) {
    if (res_ui.artifact_status.find("load failed") != std::string::npos) {
      img_ui.residual_overlay_block_reason = "residual artifact load failed";
    } else {
      img_ui.residual_overlay_block_reason = "residual artifact not loaded";
    }
    return;
  }
  if (selected_view == nullptr) {
    img_ui.residual_overlay_block_reason = "no selected reprojection view";
    return;
  }
  if (matched_residual_view_for_overlay(selected_view) == nullptr) {
    img_ui.residual_overlay_block_reason = "no matched residual view";
    return;
  }
  if (!image_loaded) {
    img_ui.residual_overlay_block_reason = "image not loaded";
    return;
  }
  img_ui.residual_overlay_block_reason.clear();
}

void draw_image_overlay_section(
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Image overlay");
  ImGui::Separator();
  ImGui::TextDisabled(
      "Detected-corner and optional residual vector overlay on loaded image.");

  auto& ui = target_obs_ui();
  auto& img_ui = image_overlay_ui();
  const CameraReprojectionViewSummary* selected_view =
      selected_reprojection_view(reproj_views);

  const CameraOverlaySessionStatus session = compute_camera_overlay_session_status(
      gather_overlay_session_inputs(reproj_views));
  draw_overlay_session_block(session);
  if (ImGui::Button("Load sample overlay session")) {
    load_sample_overlay_session(reproj_views);
  }
  ImGui::SameLine();
  ImGui::TextDisabled("(demo paths; does not auto-load image)");

  ImGui::Spacing();
  ImGui::TextUnformatted("Selected reprojection view");
  if (selected_view == nullptr) {
    ImGui::TextDisabled("  (none - select a row in Reprojection views)");
  } else {
    if (ImGui::BeginTable("selected_reproj_view", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      draw_scalar_row("frame_path",
                      selected_view->frame_path.empty()
                          ? "n/a"
                          : selected_view->frame_path.c_str());
      char idx_buf[32];
      std::snprintf(idx_buf, sizeof(idx_buf), "%zu", selected_view->view_index);
      draw_scalar_row("view_index", idx_buf);
      draw_double_row("rmse_px", selected_view->rmse_px,
                      selected_view->has_rmse_px);
      draw_double_row("max_error_px", selected_view->max_error_px,
                      selected_view->has_max_error_px);
      ImGui::EndTable();
    }
  }

  if (ImGui::Button("Use selected view for overlay")) {
    if (selected_view == nullptr) {
      img_ui.load_status = "select a reprojection view row first";
      workbench_set_status("Overlay sync: select a reprojection view");
    } else {
      sync_selected_reprojection_view_for_overlay(*selected_view, ui, img_ui);
    }
  }
  ImGui::SameLine();
  if (ImGui::Button("Use selected view and load image")) {
    if (selected_view == nullptr) {
      img_ui.load_status = "select a reprojection view row first";
      workbench_set_status("Overlay sync+load: select a reprojection view");
    } else if (!ui.has_loaded) {
      img_ui.load_status = "Load target_observations.yaml first";
      workbench_set_status("Overlay sync+load: load target observations first");
    } else {
      sync_and_load_selected_reprojection_view(*selected_view, ui, img_ui);
    }
  }

  ImGui::Spacing();
  ImGui::TextUnformatted("Target observations path");
  ImGui::SetNextItemWidth(-1.0f);
  ImGui::InputText("##target_obs_path", ui.path_input, sizeof(ui.path_input));
  if (ImGui::Button("Load target observations")) {
    ui.loaded     = load_camera_target_observations(ui.path_input);
    ui.has_loaded = true;
    ui.selected_frame = 0;
  }
  ImGui::SameLine();
  if (ImGui::Button("Load observations sample")) {
    std::snprintf(
        ui.path_input, sizeof(ui.path_input), "%s",
        "examples/artifacts/camera_target_observations_minimal/"
        "target_observations.yaml");
    ui.loaded     = load_camera_target_observations(ui.path_input);
    ui.has_loaded = true;
    ui.selected_frame = 0;
  }

  if (!ui.has_loaded) {
    return;
  }

  if (!target_observations_load_ok(ui.loaded)) {
    ImGui::TextUnformatted("Target observations load failed");
    draw_target_observations_summary(ui.loaded);
    return;
  }

  draw_target_observations_summary(ui.loaded);
  draw_observation_frames_table(ui);

  if (img_ui.has_association) {
    ImGui::Spacing();
    ImGui::TextUnformatted("Association status");
    ImGui::Text("match kind: %s",
                camera_overlay_association_kind_label(img_ui.last_association.kind));
    if (img_ui.last_association.observation_index) {
      const auto& matched = ui.loaded.frames[*img_ui.last_association
                                                   .observation_index];
      ImGui::Text("matched observation frame_path: %s",
                  matched.frame_path.empty() ? "n/a" : matched.frame_path.c_str());
    } else {
      ImGui::TextUnformatted("matched observation frame: n/a");
    }
    for (const auto& w : img_ui.last_association.warnings) {
      ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "%s", w.c_str());
    }
    if (!img_ui.has_image_directory) {
      ImGui::TextDisabled("Set image directory to resolve and load image.");
    }
  }

  if (ui.selected_frame >= 0 &&
      ui.selected_frame < static_cast<int>(ui.loaded.frames.size())) {
    draw_corner_preview(ui.loaded.frames[static_cast<std::size_t>(
        ui.selected_frame)]);
  }

  if (reproj_views && !reproj_views->empty()) {
    const auto assoc = summarize_observations_vs_reprojection(ui.loaded,
                                                              *reproj_views);
    ImGui::Spacing();
    ImGui::TextUnformatted("Association preview (basename frame_path)");
    if (ImGui::BeginTable("obs_assoc", 2,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
      draw_size_row("matched_by_frame_path", assoc.matched_by_frame_path, true);
      draw_size_row("unmatched_observations", assoc.unmatched_observations,
                    true);
      draw_size_row("unmatched_reprojection_views",
                    assoc.unmatched_reprojection_views, true);
      ImGui::EndTable();
    }
  }

  ImGui::Spacing();
  ImGui::TextUnformatted("Image directory path");
  ImGui::SetNextItemWidth(-1.0f);
  ImGui::InputText("##image_dir_path", img_ui.image_dir_input,
                   sizeof(img_ui.image_dir_input));
  if (ImGui::Button("Set image directory")) {
    img_ui.image_directory =
        std::filesystem::path(img_ui.image_dir_input);
    img_ui.has_image_directory = true;
    img_ui.load_status.clear();
  }
  ImGui::SameLine();
  if (ImGui::Button("Load sample overlay images")) {
    std::snprintf(img_ui.image_dir_input, sizeof(img_ui.image_dir_input), "%s",
                  "examples/artifacts/camera_overlay_minimal/images");
    img_ui.image_directory =
        std::filesystem::path(img_ui.image_dir_input);
    img_ui.has_image_directory = true;
    if (!ui.has_loaded || !target_observations_load_ok(ui.loaded)) {
      std::snprintf(
          ui.path_input, sizeof(ui.path_input), "%s",
          "examples/artifacts/camera_target_observations_minimal/"
          "target_observations.yaml");
      ui.loaded     = load_camera_target_observations(ui.path_input);
      ui.has_loaded = true;
      ui.selected_frame = 0;
    }
    img_ui.load_status = "sample image directory set";
  }

  if (img_ui.has_image_directory) {
    ImGui::Text("current image directory: %s",
                img_ui.image_directory.string().c_str());
  }

  if (ui.selected_frame >= 0 &&
      ui.selected_frame < static_cast<int>(ui.loaded.frames.size())) {
    const auto& frame =
        ui.loaded.frames[static_cast<std::size_t>(ui.selected_frame)];
    ImGui::Text("selected observation frame_path: %s",
                frame.frame_path.empty() ? "n/a" : frame.frame_path.c_str());

    if (img_ui.has_image_directory) {
      img_ui.last_resolve = resolve_camera_image_path(img_ui.image_directory,
                                                      frame.frame_path);
      if (img_ui.last_resolve.ok) {
        ImGui::Text("resolved image path: %s",
                    img_ui.last_resolve.path.string().c_str());
        ImGui::Text("resolution: %s", img_ui.last_resolve.match_kind.c_str());
      } else {
        ImGui::TextUnformatted("resolved image path: n/a");
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s",
                           img_ui.last_resolve.error.c_str());
      }
    }
  }

  if (ImGui::Button("Load selected image")) {
    if (load_image_for_selected_frame(ui, img_ui)) {
      workbench_set_status("Overlay: loaded selected image");
    }
  }

  const bool observations_ok = target_observations_load_ok(ui.loaded);
  const LoadedCameraImage* loaded_ptr =
      img_ui.loaded_image.texture_valid ? &img_ui.loaded_image : nullptr;
  const CameraOverlayAssociationKind assoc_kind =
      img_ui.has_association ? img_ui.last_association.kind
                             : CameraOverlayAssociationKind::None;
  const OverlayConsistencyReport consistency = compute_overlay_consistency(
      selected_view, observations_ok ? &ui.loaded : nullptr, ui.selected_frame,
      loaded_ptr, img_ui.has_image_directory, observations_ok, assoc_kind);
  draw_overlay_consistency_block(consistency);

  if (!img_ui.load_status.empty()) {
    ImGui::TextUnformatted("image load status");
    ImGui::SameLine();
    ImGui::TextWrapped("%s", img_ui.load_status.c_str());
  }

  const bool has_selected_frame =
      ui.selected_frame >= 0 &&
      ui.selected_frame < static_cast<int>(ui.loaded.frames.size());
  const CameraObservationFrame* selected_frame_ptr =
      has_selected_frame
          ? &ui.loaded.frames[static_cast<std::size_t>(ui.selected_frame)]
          : nullptr;

  ImGui::TextDisabled(
      "Cyan circles = detected target corners (target_observations.yaml). "
      "Colored circles/lines = residual overlay (observed -> projected, "
      "reprojection_residuals.yaml). Visual-only threshold colors.");

  ImGui::Checkbox("Show detected corners", &img_ui.show_corners);
  ImGui::SameLine();
  ImGui::Checkbox("Show corner IDs", &img_ui.show_corner_ids);
  ImGui::SetNextItemWidth(120.0f);
  ImGui::SliderFloat("Marker radius", &img_ui.marker_radius, 1.0f, 10.0f, "%.0f px");

  ImGui::Separator();
  ImGui::TextUnformatted("Residual vector overlay");
  ImGui::Checkbox("Show residual overlay", &img_ui.show_residual_overlay);
  ImGui::SameLine();
  ImGui::Checkbox("Show projected points", &img_ui.show_projected_points);
  ImGui::SameLine();
  ImGui::Checkbox("Show residual vectors", &img_ui.show_residual_vectors);
  ImGui::Checkbox("Color by residual norm", &img_ui.color_by_residual_norm);
  ImGui::SetNextItemWidth(140.0f);
  ImGui::SliderFloat("Vector scale", &img_ui.vector_scale, 0.1f, 10.0f, "%.1f");
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputFloat("Warning threshold px", &img_ui.warning_threshold_px, 0.1f, 1.0f,
                    "%.1f");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(100.0f);
  ImGui::InputFloat("Severe threshold px", &img_ui.severe_threshold_px, 0.1f, 1.0f,
                    "%.1f");

  const bool residuals_loaded =
      residual_overlay_ui().has_loaded &&
      camera_residuals_load_ok(residual_overlay_ui().loaded);
  const CameraViewResiduals* matched_residual =
      matched_residual_view_for_overlay(selected_view);
  update_residual_overlay_block_reason(
      img_ui, selected_view, img_ui.loaded_image.texture_valid);

  auto& res_ui = residual_overlay_ui();
  ImGui::TextUnformatted(res_ui.artifact_status.c_str());
  ImGui::Text("residual artifact loaded: %s", residuals_loaded ? "yes" : "no");
  ImGui::Text("matched residual view: %s", matched_residual ? "yes" : "no");
  if (!img_ui.residual_overlay_block_reason.empty()) {
    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.2f, 1.0f), "residual overlay: %s",
                       img_ui.residual_overlay_block_reason.c_str());
  }
  if (matched_residual != nullptr) {
    ImGui::Text("residual corners: %zu", matched_residual->corners.size());
    if (img_ui.show_residual_overlay && img_ui.residual_overlay_block_reason.empty()) {
      ImGui::Text("drawn residuals: %zu",
                  img_ui.residual_overlay_stats.drawn_count);
      ImGui::Text("skipped residuals: %zu",
                  img_ui.residual_overlay_stats.skipped_non_finite +
                      img_ui.residual_overlay_stats.skipped_out_of_bounds);
      ImGui::Text("out-of-bounds residuals: %zu",
                  img_ui.residual_overlay_stats.skipped_out_of_bounds);
      ImGui::Text("max residual_norm_px (view): %.4f",
                  img_ui.residual_overlay_stats.max_residual_norm_px);
      ImGui::Text("thresholds: warning >= %.1f px, severe >= %.1f px",
                  img_ui.warning_threshold_px, img_ui.severe_threshold_px);
    }
  }

  if (img_ui.loaded_image.texture_valid) {
    ImGui::Text("image dimensions: %dx%d, %d channels",
                img_ui.loaded_image.width, img_ui.loaded_image.height,
                img_ui.loaded_image.channels);

    if (selected_frame_ptr != nullptr) {
      ImGui::Text("overlay frame_path: %s",
                  selected_frame_ptr->frame_path.empty()
                      ? "n/a"
                      : selected_frame_ptr->frame_path.c_str());
      ImGui::Text("corner count: %zu", selected_frame_ptr->corners.size());
    } else {
      ImGui::TextDisabled(
          "select an observation frame to draw detected corner overlay");
    }

    const bool draw_corners =
        selected_frame_ptr != nullptr && img_ui.show_corners;
    const bool draw_residuals =
        img_ui.show_residual_overlay && matched_residual != nullptr &&
        img_ui.residual_overlay_block_reason.empty();

    CameraOverlayRenderOptions corner_opts;
    corner_opts.show_corners       = img_ui.show_corners;
    corner_opts.show_corner_ids    = img_ui.show_corner_ids;
    corner_opts.marker_radius      = img_ui.marker_radius;
    corner_opts.aprilgrid_config   = ui.loaded.aprilgrid_label_config;

    CameraResidualOverlayRenderOptions residual_opts;
    residual_opts.show_projected_points  = img_ui.show_projected_points;
    residual_opts.show_residual_vectors  = img_ui.show_residual_vectors;
    residual_opts.color_by_residual_norm = img_ui.color_by_residual_norm;
    residual_opts.vector_scale           = static_cast<double>(img_ui.vector_scale);
    residual_opts.warning_threshold_px   = img_ui.warning_threshold_px;
    residual_opts.severe_threshold_px    = img_ui.severe_threshold_px;
    residual_opts.observed_radius        = img_ui.residual_observed_radius;
    residual_opts.projected_radius       = img_ui.residual_projected_radius;
    residual_opts.vector_thickness       = img_ui.residual_vector_thickness;

    draw_loaded_image_preview_with_overlay(
        img_ui.loaded_image, draw_corners ? selected_frame_ptr : nullptr,
        corner_opts, draw_corners ? &img_ui.overlay_stats : nullptr,
        draw_residuals ? matched_residual : nullptr, residual_opts,
        draw_residuals ? &img_ui.residual_overlay_stats : nullptr);

    if (draw_corners) {
      ImGui::Text("drawn corner count: %zu", img_ui.overlay_stats.drawn_count);
      ImGui::Text("skipped corner count: %zu",
                  img_ui.overlay_stats.skipped_non_finite +
                      img_ui.overlay_stats.skipped_out_of_bounds);
      if (img_ui.overlay_stats.skipped_out_of_bounds > 0) {
        ImGui::Text("out-of-bounds corners skipped: %zu",
                    img_ui.overlay_stats.skipped_out_of_bounds);
      }
    }
  }

}

void draw_residual_corners_table(const CameraViewResiduals& view) {
  if (ImGui::BeginTable("residual_corners", 10,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                            ImGuiTableFlags_ScrollY,
                        ImVec2(0.0f, 180.0f))) {
    ImGui::TableSetupColumn("id");
    ImGui::TableSetupColumn("row");
    ImGui::TableSetupColumn("col");
    ImGui::TableSetupColumn("obs_x");
    ImGui::TableSetupColumn("obs_y");
    ImGui::TableSetupColumn("proj_x");
    ImGui::TableSetupColumn("proj_y");
    ImGui::TableSetupColumn("res_x");
    ImGui::TableSetupColumn("res_y");
    ImGui::TableSetupColumn("norm_px");
    ImGui::TableHeadersRow();
    for (const auto& c : view.corners) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::Text("%d", c.id);
      ImGui::TableSetColumnIndex(1);
      ImGui::Text("%d", c.row);
      ImGui::TableSetColumnIndex(2);
      ImGui::Text("%d", c.col);
      ImGui::TableSetColumnIndex(3);
      ImGui::Text("%.3f", c.observed_x);
      ImGui::TableSetColumnIndex(4);
      ImGui::Text("%.3f", c.observed_y);
      ImGui::TableSetColumnIndex(5);
      ImGui::Text("%.3f", c.projected_x);
      ImGui::TableSetColumnIndex(6);
      ImGui::Text("%.3f", c.projected_y);
      ImGui::TableSetColumnIndex(7);
      ImGui::Text("%.3f", c.residual_x);
      ImGui::TableSetColumnIndex(8);
      ImGui::Text("%.3f", c.residual_y);
      ImGui::TableSetColumnIndex(9);
      ImGui::Text("%.4f", c.residual_norm_px);
    }
    ImGui::EndTable();
  }
}

void draw_calibration_report_text_preview(const std::string& text) {
  ImGui::TextUnformatted("scrollable text preview");
  if (ImGui::BeginChild("calibration_report_preview", ImVec2(0.0f, 220.0f),
                        true, ImGuiWindowFlags_HorizontalScrollbar)) {
    std::istringstream in(text);
    std::string        line;
    while (std::getline(in, line)) {
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (line.empty()) {
        ImGui::Spacing();
      } else {
        ImGui::TextUnformatted(line.c_str());
      }
    }
  }
  ImGui::EndChild();  // must be called regardless of BeginChild return value
}

void draw_calibration_report_section() {
  ImGui::Spacing();
  ImGui::TextUnformatted("Calibration report");
  ImGui::TextDisabled(
      "Plain markdown preview from calibration_report.md (M5ad). Not a formatted "
      "renderer.");

  auto& rep_ui = calibration_report_ui();
  ImGui::InputText("Report path", rep_ui.path_input, sizeof(rep_ui.path_input));
  if (ImGui::Button("Load calibration report")) {
    rep_ui.loaded     = load_camera_calibration_report(rep_ui.path_input);
    rep_ui.has_loaded = true;
    if (camera_calibration_report_load_ok(rep_ui.loaded)) {
      rep_ui.load_source     = CalibrationReportLoadSource::Manual;
      rep_ui.artifact_status = "Calibration report: manually loaded";
      rep_ui.load_status     = "manually loaded";
    } else {
      rep_ui.load_source     = CalibrationReportLoadSource::None;
      rep_ui.artifact_status = "Calibration report: load failed";
      rep_ui.load_status     = rep_ui.loaded.errors.empty()
                                   ? "load failed"
                                   : rep_ui.loaded.errors.front();
    }
  }
  ImGui::SameLine();
  if (ImGui::Button("Load sample report")) {
    std::snprintf(rep_ui.path_input, sizeof(rep_ui.path_input), "%s",
                  "examples/artifacts/camera_report_minimal/calibration_report.md");
    rep_ui.loaded     = load_camera_calibration_report(rep_ui.path_input);
    rep_ui.has_loaded = true;
    if (camera_calibration_report_load_ok(rep_ui.loaded)) {
      rep_ui.load_source     = CalibrationReportLoadSource::Manual;
      rep_ui.artifact_status = "Calibration report: manually loaded";
      rep_ui.load_status     = "manually loaded (sample)";
    } else {
      rep_ui.load_source     = CalibrationReportLoadSource::None;
      rep_ui.artifact_status = "Calibration report: load failed";
      rep_ui.load_status     = "load failed";
    }
  }

  ImGui::TextUnformatted(rep_ui.artifact_status.c_str());
  if (!rep_ui.load_status.empty()) {
    ImGui::Text("Load status: %s", rep_ui.load_status.c_str());
  }

  if (!rep_ui.has_loaded || !camera_calibration_report_load_ok(rep_ui.loaded)) {
    draw_string_list("Report load errors", rep_ui.loaded.errors);
    draw_string_list("Report load warnings", rep_ui.loaded.warnings);
    return;
  }

  const auto& doc = rep_ui.loaded;
  if (ImGui::BeginTable("calibration_report_meta", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("report path",
                    doc.path.empty() ? "n/a" : doc.path.string().c_str());
    draw_size_row("byte_count", doc.byte_count, true);
    draw_size_row("line_count", doc.line_count, true);
    ImGui::EndTable();
  }

  ImGui::TextUnformatted("report headings");
  if (doc.headings.empty()) {
    ImGui::TextDisabled("  (none)");
  } else {
    for (const auto& heading : doc.headings) {
      ImGui::BulletText("%s", heading.c_str());
    }
  }

  draw_calibration_report_text_preview(doc.text);
}

void draw_residual_overlay_section(
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  ImGui::Spacing();
  ImGui::TextUnformatted("Residual overlay");
  ImGui::TextDisabled(
      "Per-corner residual summary (M5v). Enable residual vector overlay in Image overlay.");

  auto& res_ui = residual_overlay_ui();
  ImGui::InputText("Residual artifact path", res_ui.path_input,
                   sizeof(res_ui.path_input));
  if (ImGui::Button("Load residual artifact")) {
    res_ui.loaded     = load_camera_reprojection_residuals(res_ui.path_input);
    res_ui.has_loaded = true;
    res_ui.has_association = false;
    if (camera_residuals_load_ok(res_ui.loaded)) {
      res_ui.load_source     = CameraResidualLoadSource::Manual;
      res_ui.artifact_status = "Residual artifact: manually loaded";
      res_ui.load_status     = "manually loaded";
    } else {
      res_ui.load_source     = CameraResidualLoadSource::None;
      res_ui.artifact_status = "Residual artifact: load failed";
      res_ui.load_status     = res_ui.loaded.errors.empty()
                                   ? "load failed"
                                   : res_ui.loaded.errors.front();
    }
  }
  ImGui::SameLine();
  if (ImGui::Button("Load residual sample")) {
    std::snprintf(res_ui.path_input, sizeof(res_ui.path_input), "%s",
                  "examples/artifacts/camera_residuals_minimal/"
                  "reprojection_residuals.yaml");
    res_ui.loaded     = load_camera_reprojection_residuals(res_ui.path_input);
    res_ui.has_loaded = true;
    res_ui.has_association = false;
    if (camera_residuals_load_ok(res_ui.loaded)) {
      res_ui.load_source     = CameraResidualLoadSource::Manual;
      res_ui.artifact_status = "Residual artifact: manually loaded";
      res_ui.load_status     = "manually loaded (sample)";
    } else {
      res_ui.load_source     = CameraResidualLoadSource::None;
      res_ui.artifact_status = "Residual artifact: load failed";
      res_ui.load_status     = "load failed";
    }
  }

  ImGui::TextUnformatted(res_ui.artifact_status.c_str());
  if (!res_ui.load_status.empty()) {
    ImGui::Text("Load status: %s", res_ui.load_status.c_str());
  }

  if (!res_ui.has_loaded || !camera_residuals_load_ok(res_ui.loaded)) {
    draw_string_list("Residual load errors", res_ui.loaded.errors);
    return;
  }

  const auto& doc = res_ui.loaded;
  ImGui::Text("Load status: %s", res_ui.load_status.c_str());
  if (ImGui::BeginTable("residual_summary", 2,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    draw_scalar_row("schema", doc.schema.empty() ? "n/a" : doc.schema.c_str());
    draw_scalar_row("sensor_id",
                    doc.sensor_id.empty() ? "n/a" : doc.sensor_id.c_str());
    draw_scalar_row("solver_name",
                    doc.solver_name.empty() ? "n/a" : doc.solver_name.c_str());
    draw_scalar_row("camera_model",
                    doc.camera_model.empty() ? "n/a" : doc.camera_model.c_str());
    if (doc.has_image_width && doc.has_image_height) {
      char size_buf[64];
      std::snprintf(size_buf, sizeof(size_buf), "%zux%zu", doc.image_width,
                    doc.image_height);
      draw_scalar_row("image_size", size_buf);
    } else {
      draw_scalar_row("image_size", "n/a");
    }
    draw_size_row("view_count", doc.view_count, true);
    draw_size_row("total_point_count", doc.total_point_count, true);
    draw_double_row("rmse_px", doc.rmse_px, doc.has_rmse_px);
    draw_double_row("mean_error_px", doc.mean_error_px, doc.has_mean_error_px);
    draw_double_row("median_error_px", doc.median_error_px,
                    doc.has_median_error_px);
    draw_double_row("max_error_px", doc.max_error_px, doc.has_max_error_px);
    ImGui::EndTable();
  }

  if (!doc.convention.residual_x.empty() || !doc.convention.residual_y.empty()) {
    ImGui::TextUnformatted("Residual convention");
    ImGui::BulletText("residual_x: %s",
                      doc.convention.residual_x.empty()
                          ? "n/a"
                          : doc.convention.residual_x.c_str());
    ImGui::BulletText("residual_y: %s",
                      doc.convention.residual_y.empty()
                          ? "n/a"
                          : doc.convention.residual_y.c_str());
    if (!doc.convention.units.empty()) {
      ImGui::BulletText("units: %s", doc.convention.units.c_str());
    }
  }

  draw_string_list("Residual warnings", doc.warnings);
  ImGui::TextDisabled(
      "Residual vectors: observed circle -> projected (line). Convention: projected - observed.");

  const CameraReprojectionViewSummary* selected_view =
      reproj_views == nullptr ? nullptr : selected_reprojection_view(reproj_views);
  if (selected_view == nullptr) {
    ImGui::TextWrapped(
        "Select a reprojection view to inspect residual corners.");
    return;
  }

  res_ui.last_association =
      match_reprojection_view_to_residual_view(*selected_view, doc);
  res_ui.has_association = true;

  ImGui::Separator();
  ImGui::TextUnformatted("Residual corners");
  ImGui::Text("Selected reprojection view: %s",
              selected_view->frame_path.empty() ? "(none)"
                                                : selected_view->frame_path.c_str());

  if (res_ui.last_association.residual_view_index) {
    const auto idx = *res_ui.last_association.residual_view_index;
    const auto& rv = doc.views[idx];
    ImGui::Text("Matched residual view (%s): %s",
                camera_residual_association_kind_label(
                    res_ui.last_association.kind),
                rv.frame_path.empty() ? "(none)" : rv.frame_path.c_str());
    draw_double_row("view rmse_px", rv.rmse_px, rv.has_rmse_px);
    draw_double_row("view max_error_px", rv.max_error_px, rv.has_max_error_px);
    draw_residual_corners_table(rv);
  } else {
    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.2f, 1.0f),
                       "No matching residual view for selected reprojection view.");
    draw_string_list("Association warnings", res_ui.last_association.warnings);
  }
}

void draw_camera_artifact_panel(
    const CameraArtifactSummary& camera,
    const std::vector<CameraReprojectionViewSummary>* reproj_views) {
  const std::vector<CameraReprojectionViewSummary>* views_ptr = reproj_views;
  if (views_ptr == nullptr) {
    views_ptr = &camera.views;
  }
  draw_camera_result_section(camera);
  draw_intrinsics_section(camera);
  draw_quality_section(camera);
  draw_dataset_preflight_section(camera);
  draw_reprojection_metrics_section(camera);
  draw_quality_diagnostics_section(camera);
  draw_top_views_section(camera);
  draw_calibration_report_section();
  draw_reprojection_views_section(camera);
  draw_image_overlay_section(views_ptr);
  draw_residual_overlay_section(views_ptr);
}

}  // namespace mscal::gui::workbench
