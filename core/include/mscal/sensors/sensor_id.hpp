// SensorId — strong identifier for any sensor reference in mscal.
//
// (kind, id) pair. The string id is the user-facing handle (e.g. "imu0",
// "cam_front", "lidar_top"). The kind is a strong enum so consumers can
// reject mis-typed wiring early.

#pragma once

#include <functional>
#include <string>
#include <string_view>
#include <utility>

namespace mscal {

enum class SensorKind {
  Unknown,
  Imu,
  Camera,
  Lidar,
};

constexpr std::string_view sensor_kind_name(SensorKind k) noexcept {
  switch (k) {
    case SensorKind::Unknown: return "unknown";
    case SensorKind::Imu:     return "imu";
    case SensorKind::Camera:  return "camera";
    case SensorKind::Lidar:   return "lidar";
  }
  return "unknown";
}

class SensorId {
 public:
  SensorId() = default;
  SensorId(SensorKind kind, std::string id) noexcept
      : kind_{kind}, id_{std::move(id)} {}

  SensorKind         kind() const noexcept { return kind_; }
  const std::string& id()   const noexcept { return id_; }

  bool empty() const noexcept {
    return kind_ == SensorKind::Unknown && id_.empty();
  }

  std::string to_string() const {
    std::string out{sensor_kind_name(kind_)};
    out.push_back(':');
    out.append(id_);
    return out;
  }

  friend bool operator==(const SensorId& a, const SensorId& b) noexcept {
    return a.kind_ == b.kind_ && a.id_ == b.id_;
  }
  friend bool operator!=(const SensorId& a, const SensorId& b) noexcept {
    return !(a == b);
  }
  friend bool operator<(const SensorId& a, const SensorId& b) noexcept {
    if (a.kind_ != b.kind_) {
      return static_cast<int>(a.kind_) < static_cast<int>(b.kind_);
    }
    return a.id_ < b.id_;
  }

 private:
  SensorKind  kind_{SensorKind::Unknown};
  std::string id_{};
};

}  // namespace mscal

namespace std {
template <>
struct hash<::mscal::SensorId> {
  size_t operator()(const ::mscal::SensorId& s) const noexcept {
    return hash<string>{}(s.id())
         ^ (hash<int>{}(static_cast<int>(s.kind())) << 1);
  }
};
}  // namespace std
