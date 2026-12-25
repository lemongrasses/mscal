#pragma once

// capture.json of a recording that did not come from a camera directly, held to the byte (tests/fixtures/capture_manifests, written
// by 8dccb0c, before mscal.capture/6). Only what differs from run to run is replaced: times, process, host, program version,
// the folder a replay read and the ROS domain of the environment.

#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

#include "mscal/model/records.hpp"

namespace mscal::testing_golden {

inline std::string text_of(const std::filesystem::path& p) {
  std::ifstream f(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

inline void expect_manifest_as_before(const std::filesystem::path& recording, const std::string& name) {
  std::string text = text_of(recording / "capture.json");
  const auto m = model::Json::parse(text);
  const auto blank = [&](const std::string& key, const model::Json& v) {
    const std::string was = "\"" + key + "\": " + v.dump(), now = "\"" + key + "\": \"*\"";
    const auto at = text.find(was);
    ASSERT_NE(at, std::string::npos) << key;
    text.replace(at, was.size(), now);
  };
  blank("version", m["software"]["version"]);
  blank("started_utc", m["started_utc"]);
  blank("finished_utc", m["finished_utc"]);
  blank("anchor_steady_ns", m["time_base"]["anchor_steady_ns"]);
  blank("anchor_utc_ns", m["time_base"]["anchor_utc_ns"]);
  blank("pid", m["writer"]["pid"]);
  blank("host", m["writer"]["host"]);
  for (const char* key : {"source", "ros_domain_id"}) {
    if (m["settings_snapshot"].contains(key)) blank(key, m["settings_snapshot"][key]);
  }
  EXPECT_EQ(text, text_of(std::filesystem::path(MSCAL_FIXTURES_DIR) / "capture_manifests" / (name + ".json")));
}

}  // namespace mscal::testing_golden
