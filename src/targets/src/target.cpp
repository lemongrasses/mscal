#include "mscal/targets/target.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>

#include "mscal/model/records.hpp"

namespace mscal::targets {
namespace {

template <class... Ts>
struct Overloaded : Ts... {
  using Ts::operator()...;
};
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;

YAML::Node first_of(const YAML::Node& root, std::initializer_list<const char*> keys) {
  for (const char* k : keys) {
    if (root[k]) return root[k];
  }
  return YAML::Node{};
}

template <class T>
Status read_scalar(const YAML::Node& n, const char* field, T* out) {
  if (!n || !n.IsScalar()) {
    return make_error("target.invalid", std::string("missing or non-scalar '") + field + "'");
  }
  try {
    *out = n.as<T>();
  } catch (const std::exception& e) {
    return make_error("target.invalid", std::string("bad value for '") + field + "': " + e.what());
  }
  return ok_status();
}

// From the two sizes of a file or a record. Equal ones are a board of square squares, and are kept as such.
Checkerboard checkerboard(int rows, int cols, double col_m, double row_m) {
  Checkerboard c;
  c.rows = rows, c.cols = cols;
  if (std::abs(row_m - col_m) <= 1e-9) c.square_size_m = row_m;
  else c.col_spacing_m = col_m, c.row_spacing_m = row_m;
  return c;
}

}  // namespace

std::string type_name(const TargetConfig& t) {
  return std::visit(Overloaded{[](const Checkerboard&) { return std::string("checkerboard"); },
                               [](const AprilGrid&) { return std::string("aprilgrid"); },
                               [](const CheckerboardSet&) { return std::string("checkerboard_set"); }},
                    t);
}

Status validate(const TargetConfig& t) {
  return std::visit(
      Overloaded{
          [](const Checkerboard& c) -> Status {
            if (c.rows < 2 || c.cols < 2) {
              return make_error("target.invalid", "checkerboard needs >= 2 inner corners per side");
            }
            if (!c.two_sizes()) {
              if (!(c.square_size_m > 0.0)) return make_error("target.invalid", "square size must be > 0");
              return ok_status();
            }
            if (c.square_size_m != 0.0) return make_error("target.invalid", "a checkerboard has one square size or two, not both");
            if (!(c.col_spacing_m > 0.0) || !(c.row_spacing_m > 0.0) || !std::isfinite(c.col_spacing_m) || !std::isfinite(c.row_spacing_m)) {
              return make_error("target.invalid", "both square sizes must be > 0");
            }
            if (c.rows == c.cols) {
              return make_error("target.unsupported", "a checkerboard with two square sizes needs more corners one way than the other: with as many "
                                                      "rows as columns it cannot be told in a picture which way round it is");
            }
            return ok_status();
          },
          [](const AprilGrid& a) -> Status {
            if (a.tag_rows < 1 || a.tag_cols < 1) return make_error("target.invalid", "aprilgrid needs >= 1 tag");
            if (!(a.tag_size_m > 0.0)) return make_error("target.invalid", "tag size must be > 0");
            if (a.tag_spacing < 0.0) return make_error("target.invalid", "tag spacing must be >= 0");
            if (a.tag_border_bits < 0 || a.tag_border_bits > 2) {
              return make_error("target.invalid", "tag_border_bits must be 0 (auto), 1 or 2");
            }
            if (!(a.edge_margin_px >= 0.0) || !std::isfinite(a.edge_margin_px)) {
              return make_error("target.invalid", "edge_margin_px must be >= 0 (0 = off)");
            }
            if (a.tag_family != "tag36h11") {
              return make_error("target.unsupported", "only tag36h11 AprilGrids are supported");
            }
            return ok_status();
          },
          [](const CheckerboardSet& s) -> Status {
            if (!(s.square_size_m > 0.0)) return make_error("target.invalid", "square size must be > 0");
            if (s.min_corners < 9) return make_error("target.invalid", "checkerboard_set min_corners must be >= 9");
            return ok_status();
          }},
      t);
}

int point_count(const TargetConfig& t) {
  return std::visit(Overloaded{[](const Checkerboard& c) { return c.rows * c.cols; },
                               [](const AprilGrid& a) { return a.tag_rows * a.tag_cols * 4; },
                               [](const CheckerboardSet&) { return 0; }},
                    t);
}

int board_of(const TargetConfig& t, int id) {
  return std::holds_alternative<CheckerboardSet>(t) ? id >> 16 : 0;
}

std::optional<std::array<double, 4>> print_edges(const TargetConfig& t) {
  if (const auto* c = std::get_if<Checkerboard>(&t)) return {{-c->col_m(), -c->row_m(), c->cols * c->col_m(), c->rows * c->row_m()}};
  const auto* a = std::get_if<AprilGrid>(&t);
  if (!a) return {};
  const auto along = [&](int tags) { return a->tag_size_m * (tags + (tags - 1) * a->tag_spacing); };
  return {{0, 0, along(a->tag_cols), along(a->tag_rows)}};
}

std::array<double, 3> object_point(const TargetConfig& t, int id) {
  return std::visit(
      Overloaded{
          [id](const Checkerboard& c) -> std::array<double, 3> {
            const int r = id / c.cols;
            const int col = id % c.cols;
            return {col * c.col_m(), r * c.row_m(), 0.0};
          },
          [id](const AprilGrid& a) -> std::array<double, 3> {
            const int tag = id / 4;
            const int k = id % 4;
            const double size = a.tag_size_m;
            const double pitch = size * (1.0 + a.tag_spacing);
            const double x0 = (tag % a.tag_cols) * pitch;
            const double y0 = (tag / a.tag_cols) * pitch;
            switch (k) {
              case 0: return {x0, y0, 0.0};
              case 1: return {x0 + size, y0, 0.0};
              case 2: return {x0 + size, y0 + size, 0.0};
              default: return {x0, y0 + size, 0.0};
            }
          },
          [id](const CheckerboardSet& s) -> std::array<double, 3> {
            const int r = (id >> 8) & 0xff;
            const int col = id & 0xff;
            return {col * s.square_size_m, r * s.square_size_m, 0.0};
          }},
      t);
}

Result<TargetConfig> load_kalibr_yaml(const std::filesystem::path& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const std::exception& e) {
    return make_error("target.invalid", "cannot read target YAML '" + path.string() + "': " + e.what());
  }
  if (!root.IsMap()) return make_error("target.invalid", "target YAML root must be a mapping");
  std::string type;
  MSCAL_TRY(read_scalar(first_of(root, {"target_type", "targetType"}), "target_type", &type));

  TargetConfig out;
  if (type == "aprilgrid") {
    AprilGrid a;
    MSCAL_TRY(read_scalar(first_of(root, {"tagRows", "tag_rows"}), "tagRows", &a.tag_rows));
    MSCAL_TRY(read_scalar(first_of(root, {"tagCols", "tag_cols"}), "tagCols", &a.tag_cols));
    MSCAL_TRY(read_scalar(first_of(root, {"tagSize", "tag_size"}), "tagSize", &a.tag_size_m));
    MSCAL_TRY(read_scalar(first_of(root, {"tagSpacing", "tag_spacing"}), "tagSpacing", &a.tag_spacing));
    if (auto fam = first_of(root, {"tagFamily", "tag_family"}); fam && fam.IsScalar()) {
      a.tag_family = fam.as<std::string>();
    }
    if (auto bits = first_of(root, {"tagBorderBits", "tag_border_bits"}); bits.IsDefined() && !bits.IsNull()) {
      MSCAL_TRY(read_scalar(bits, "tagBorderBits", &a.tag_border_bits));
    }
    if (auto sep = first_of(root, {"separateCorners", "separate_corners"}); sep.IsDefined() && !sep.IsNull()) {
      MSCAL_TRY(read_scalar(sep, "separateCorners", &a.separate_corners));
      if (a.separate_corners < -1 || a.separate_corners > 1) {
        return make_error("target.invalid", "separateCorners must be 0, 1 or -1 (the program decides)");
      }
    }
    if (auto edge = first_of(root, {"edgeMarginPx", "edge_margin_px"}); edge.IsDefined() && !edge.IsNull()) {
      MSCAL_TRY(read_scalar(edge, "edgeMarginPx", &a.edge_margin_px));
    }
    out = a;
  } else if (type == "checkerboard") {
    Checkerboard c;
    MSCAL_TRY(read_scalar(first_of(root, {"targetRows", "target_rows"}), "targetRows", &c.rows));
    MSCAL_TRY(read_scalar(first_of(root, {"targetCols", "target_cols"}), "targetCols", &c.cols));
    YAML::Node sz = first_of(root, {"squareSizeMeters", "square_size_meters"});
    if (sz.IsDefined() && sz.IsScalar()) {  // a default Node is "defined" (null), so test IsScalar
      for (const auto& n : {first_of(root, {"rowSpacingMeters", "row_spacing_meters"}), first_of(root, {"colSpacingMeters", "col_spacing_meters"})}) {
        if (n.IsDefined() && !n.IsNull()) return make_error("target.invalid", "give squareSizeMeters, or rowSpacingMeters and colSpacingMeters, not both");
      }
      MSCAL_TRY(read_scalar(sz, "squareSizeMeters", &c.square_size_m));
    } else {
      double row = 0.0, col = 0.0;
      MSCAL_TRY(read_scalar(first_of(root, {"rowSpacingMeters", "row_spacing_meters"}),
                            "rowSpacingMeters", &row));
      MSCAL_TRY(read_scalar(first_of(root, {"colSpacingMeters", "col_spacing_meters"}),
                            "colSpacingMeters", &col));
      c = checkerboard(c.rows, c.cols, col, row);
    }
    out = c;
  } else {
    return make_error("target.unsupported", "unsupported target_type '" + type + "'");
  }
  MSCAL_TRY(validate(out));
  return out;
}

nlohmann::json to_json(const TargetConfig& t) {
  return std::visit(
      Overloaded{[](const Checkerboard& c) {
                   if (c.two_sizes()) {
                     return nlohmann::json{{"type", "checkerboard"}, {"rows", c.rows}, {"cols", c.cols},
                                           {"col_spacing_m", c.col_spacing_m}, {"row_spacing_m", c.row_spacing_m}};
                   }
                   return nlohmann::json{{"type", "checkerboard"}, {"rows", c.rows},
                                         {"cols", c.cols}, {"square_size_m", c.square_size_m}};
                 },
                 [](const AprilGrid& a) {
                   nlohmann::json j{{"type", "aprilgrid"},
                                         {"tag_rows", a.tag_rows},
                                         {"tag_cols", a.tag_cols},
                                         {"tag_size_m", a.tag_size_m},
                                         {"tag_spacing", a.tag_spacing},
                                         {"tag_family", a.tag_family},
                                         {"min_detected_tags", a.min_detected_tags},
                                         {"subpix_window", a.subpix_window},
                                         {"edge_margin_px", a.edge_margin_px},
                                         {"tag_border_bits", a.tag_border_bits},
                                         {"upsample", a.upsample},
                                         {"separate_corners", a.separate_corners},
                                         {"decode_sharpening", a.decode_sharpening},
                                         {"quad_sigma", a.quad_sigma},
                                         {"max_hamming", a.max_hamming}};
                   if (a.border_decided) j["print_decided"].push_back("tag_border_bits");
                   if (a.corners_decided) j["print_decided"].push_back("separate_corners");
                   return j;
                 },
                 [](const CheckerboardSet& s) {
                   return nlohmann::json{{"type", "checkerboard_set"},
                                         {"square_size_m", s.square_size_m},
                                         {"min_corners", s.min_corners}};
                 }},
      t);
}

Result<TargetConfig> from_json(const nlohmann::json& j) {
  try {
    const std::string type = j.at("type").get<std::string>();
    TargetConfig out;
    if (type == "checkerboard" && model::board_needs_v3(j)) {
      if (const auto field = model::unknown_board_field(j); !field.empty()) {
        return make_error("target.unsupported", "the checkerboard is described with '" + field + "', which this version of mscal does not know");
      }
      if (j.contains("square_size_m")) return make_error("target.invalid", "a checkerboard has one square size or two, not both");
      if (!j.contains("col_spacing_m") || !j.contains("row_spacing_m")) {
        return make_error("target.invalid", "a checkerboard with two square sizes needs both: col_spacing_m and row_spacing_m");
      }
      out = checkerboard(j.at("rows").get<int>(), j.at("cols").get<int>(), j["col_spacing_m"].get<double>(), j["row_spacing_m"].get<double>());
    } else if (type == "checkerboard") {
      Checkerboard c;
      c.rows = j.at("rows").get<int>(), c.cols = j.at("cols").get<int>(), c.square_size_m = j.at("square_size_m").get<double>();
      out = c;
    } else if (type == "aprilgrid") {
      AprilGrid a;
      a.tag_rows = j.at("tag_rows").get<int>();
      a.tag_cols = j.at("tag_cols").get<int>();
      a.tag_size_m = j.at("tag_size_m").get<double>();
      a.tag_spacing = j.at("tag_spacing").get<double>();
      a.tag_family = j.value("tag_family", std::string("tag36h11"));
      a.min_detected_tags = j.value("min_detected_tags", 4);
      a.subpix_window = j.value("subpix_window", 2);
      a.edge_margin_px = j.value("edge_margin_px", 0.0);
      a.tag_border_bits = j.value("tag_border_bits", 0);
      a.upsample = j.value("upsample", 1);
      a.separate_corners = j.value("separate_corners", -1);
      a.decode_sharpening = j.value("decode_sharpening", 0.25);
      a.quad_sigma = j.value("quad_sigma", 0.0);
      a.max_hamming = j.value("max_hamming", 2);
      for (const auto& field : j.value("print_decided", nlohmann::json::array())) {
        if (field == "tag_border_bits") a.border_decided = a.tag_border_bits != 0;
        if (field == "separate_corners") a.corners_decided = a.separate_corners >= 0;
      }
      out = a;
    } else if (type == "checkerboard_set") {
      CheckerboardSet s;
      s.square_size_m = j.at("square_size_m").get<double>();
      s.min_corners = j.value("min_corners", 12);
      out = s;
    } else {
      return make_error("target.unsupported", "unsupported target type '" + type + "'");
    }
    MSCAL_TRY(validate(out));
    return out;
  } catch (const std::exception& e) {
    return make_error("target.invalid", std::string("invalid target settings: ") + e.what());
  }
}

SeenBoards::SeenBoards(const TargetConfig& looked_for) {
  if (const auto* c = std::get_if<Checkerboard>(&looked_for)) looked_for_ = {c->rows, c->cols};
}

void SeenBoards::add(const Detection& d) {
  found_ += d.found() ? 1 : 0;
  if (d.seen && d.seen->whole && d.seen->rows * d.seen->cols >= kLeastCorners) ++whole_[{d.seen->rows, d.seen->cols}];
}

std::optional<SeenBoard> SeenBoards::other() const {
  if (whole_.empty()) return {};
  const auto most = std::max_element(whole_.begin(), whole_.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
  const auto right = whole_.find(looked_for_);
  if (most->second < kLeast || 4 * most->second <= found_ || most->second <= (right == whole_.end() ? 0 : right->second)) return {};
  return SeenBoard{most->first[0], most->first[1], true};
}

nlohmann::json as_stated(nlohmann::json target) {
  if (!target.is_object() || !target.contains("print_decided")) return target;
  for (const auto& field : target["print_decided"]) {
    if (field == "tag_border_bits") target[field.get<std::string>()] = 0;
    if (field == "separate_corners") target[field.get<std::string>()] = -1;
  }
  target.erase("print_decided");
  return target;
}

nlohmann::json print_record(const TargetConfig& t) {
  const auto* a = std::get_if<AprilGrid>(&t);
  if (!a) return nullptr;
  return {{"tag_border_bits", a->tag_border_bits}, {"tag_border_bits_from", a->border_decided ? "decided" : "stated"},
          {"separate_corners", a->separate_corners}, {"separate_corners_from", a->corners_decided ? "decided" : "stated"}};
}

std::string print_note(const nlohmann::json& diagnostics) {
  if (!diagnostics.is_object() || !diagnostics.contains(kPrintKey) || !diagnostics[kPrintKey].is_object()) return {};
  const auto& p = diagnostics[kPrintKey];
  const auto from = [&](const char* key) { return p.value(key, std::string()) == "decided" ? std::string("decided by the program") : std::string("as stated"); };
  const std::string corners = from("separate_corners_from"), border = from("tag_border_bits_from");
  std::string s = p.value("separate_corners", 0) > 0 ? "Board search: black squares separated" : "Board search: black squares not separated";
  if (corners != border) s += " (" + corners + ")";
  return s + ", tag borders of " + std::to_string(p.value("tag_border_bits", 0)) + (p.value("tag_border_bits", 0) == 1 ? " bit (" : " bits (") + border + ")";
}

}  // namespace mscal::targets
