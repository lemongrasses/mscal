// A checkerboard whose squares are not square (ADR-0013), from drawn pictures to an export, and where the simple page's board is kept.

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <functional>
#include <map>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/page_board.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

using model::Json;

// The rig's board at half its size: 239 x 210 mm between the outermost inner corners, where 240 x 210 was meant.
constexpr double kCol = 0.029875, kRow = 0.03;
const Json kTwo = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", kCol}, {"row_spacing_m", kRow}};
const Json kSquare = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", kRow}};
const Json kGrid = {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.055}, {"tag_spacing", 0.3}};

class TwoSquareSizes : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_two_sizes_" + new_id("t"));
    fs::create_directories(root_ / "images");
    engine_ = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(root_);
  }
  model::Run calculated(const Json& board) {
    if (dataset_.empty()) {
      const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
      auto poses = testing::random_poses(36, 8 * kCol, 7 * kRow, 21);
      testing::push_to_edges(poses, 8 * kCol, 7 * kRow, K, {640, 480});
      for (std::size_t i = 0; i < poses.size(); ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 50000000);
        cv::imwrite((root_ / "images" / name).string(), testing::render_checkerboard(K, poses[i], 8, 9, kRow, {640, 480}, kCol));
      }
      EXPECT_TRUE(engine_->add_sensor("cam0", model::SensorRole::Camera).ok());
      DatasetImport imp;
      imp.path = root_ / "images", imp.reader = "image_folder", imp.bindings["images"] = "cam0";
      dataset_ = engine_->import_dataset(imp).value().id;
    }
    TaskSpec spec;
    spec.kind = "camera_intrinsics", spec.sensors = {"cam0"}, spec.dataset_ids = {dataset_};
    spec.settings["target"] = board, spec.settings["max_detect_frames"] = 0;
    const auto task = engine_->create_task(spec);
    EXPECT_TRUE(task.ok()) << (task.ok() ? "" : task.error().to_string());
    auto run = engine_->start_run(task.value().id).value()->wait().value();
    EXPECT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
    return run;
  }
  Json stored(const char* file) { return Json::parse(read_file(root_ / "ws" / file).value()); }
  Status save(const Json& board) { return save_page_settings(engine_->store(), {{"target", board}, {"live", true}}); }

  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::string dataset_;
};

TEST_F(TwoSquareSizes, GiveTheRightLens) {
  const auto right = calculated(kTwo), wrong = calculated(kSquare);
  EXPECT_EQ(right.schema, "mscal.run.v3");
  EXPECT_EQ(right.selection["resolved_target"], kTwo);
  EXPECT_EQ(wrong.schema, "mscal.run.v2");
  const auto fx = [](const model::Run& r) { return r.result["intrinsics"]["fx"].get<double>(); };
  const auto fy = [](const model::Run& r) { return r.result["intrinsics"]["fy"].get<double>(); };
  EXPECT_NEAR(fx(right), 500, 1.5);
  EXPECT_NEAR(fy(right), 500, 1.5);
  EXPECT_NEAR(fx(right) / fy(right), 1, 0.0005);
  EXPECT_NEAR(fx(wrong) / fy(wrong), 239.0 / 240.0, 0.0005);  // 0.4 % too small one way
}

// Whatever is done with a sealed run, of any version, its file stays as it was sealed.
TEST_F(TwoSquareSizes, ASealedRunIsNeverWrittenAgain) {
  std::vector<std::string> ids{calculated(kTwo).id, calculated(kSquare).id};
  const fs::path runs = root_ / "ws" / "runs";
  {  // as a program before v2 sealed it
    const std::string old = new_id("run");
    fs::copy(runs / ids[1], runs / old, fs::copy_options::recursive);
    Json j = Json::parse(read_file(runs / old / "run.json").value());
    j["schema"] = "mscal.run.v1", j["id"] = old;
    j["content_sha256"] = store::WorkspaceStore::content_hash(j);
    std::ofstream(runs / old / "run.json") << j.dump(2);
    ids.push_back(old);
  }
  const auto now = [&] {
    std::map<std::string, std::pair<std::string, fs::file_time_type>> out;
    for (const auto& id : ids) out[id] = {read_file(runs / id / "run.json").value(), fs::last_write_time(runs / id / "run.json")};
    return out;
  };
  const auto before = now();
  engine_.reset();
  engine_ = Engine::open_workspace(root_ / "ws").value();
  for (const auto& id : ids) {
    EXPECT_EQ(engine_->store().verify_run(id).state, store::WorkspaceStore::Seal::Verified) << id;
    const auto v = engine_->validate(id, model::ValidationMode::Acceptance);
    ASSERT_TRUE(v.ok()) << v.error().to_string();
    ASSERT_TRUE(engine_->adopt(v.value().id, "tester").ok()) << id;
    const auto slots = engine_->active_slots(true);
    ASSERT_EQ(slots.size(), 1u);
    EXPECT_EQ(slots[0].active.run_id, id);
    ExportOptions o;
    o.out_dir = root_ / ("out_" + id);
    EXPECT_TRUE(engine_->export_slot(slots[0].slot_key, o).ok()) << id;
  }
  engine_.reset();
  engine_ = Engine::open_workspace(root_ / "ws").value();
  EXPECT_TRUE(now() == before);
  EXPECT_TRUE(engine_->store().unreadable_records().empty());
}

TEST_F(TwoSquareSizes, ThePagesBoardIsInOneOfTwoFiles) {
  auto& store = engine_->store();
  const fs::path own = root_ / "ws" / "page_board.json";
  EXPECT_TRUE(page_board(store).target.is_null());
  ASSERT_TRUE(save(kSquare).ok());
  EXPECT_EQ(stored("workspace.json")["settings"]["collect"], (Json{{"target", kSquare}, {"live", true}}));
  EXPECT_FALSE(fs::exists(own));
  ASSERT_TRUE(save(kTwo).ok());
  EXPECT_EQ(stored("page_board.json"), (Json{{"schema", "mscal.page_board.v1"}, {"target", kTwo}}));
  EXPECT_EQ(stored("workspace.json")["settings"]["collect"], (Json{{"target", nullptr}, {"live", true}}));  // as before a board is chosen
  EXPECT_EQ(stored("workspace.json")["schema"], "mscal.workspace.v1");
  auto b = page_board(store);
  EXPECT_EQ(b.target, kTwo);
  EXPECT_TRUE(b.both.empty() && b.unreadable.empty());
  ASSERT_TRUE(save(kGrid).ok());
  EXPECT_FALSE(fs::exists(own));
  EXPECT_EQ(page_board(store).target, kGrid);
  // Two equal sizes are one, and go where every version reads them.
  ASSERT_TRUE(save({{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", kRow}, {"row_spacing_m", kRow}}).ok());
  EXPECT_FALSE(fs::exists(own));
  EXPECT_EQ(page_board(store).target, kSquare);
}

// Stopped between the two files there are two boards, never none.
TEST_F(TwoSquareSizes, AStopBetweenTheFilesLeavesBothBoards) {
  auto& store = engine_->store();
  const fs::path ws = root_ / "ws" / "workspace.json", own = root_ / "ws" / "page_board.json";
  ASSERT_TRUE(save(kSquare).ok());
  // The second file cannot be written: something is in its place.
  const auto blocked = [](const fs::path& p, const std::function<void()>& f) {
    const fs::path aside = p.string() + ".aside";
    const bool was = fs::exists(p);
    if (was) fs::rename(p, aside);
    fs::create_directories(p / "in_the_way");
    f();
    fs::remove_all(p);
    if (was) fs::rename(aside, p);
  };
  blocked(ws, [&] { EXPECT_FALSE(save(kTwo).ok()); });
  engine_.reset();
  engine_ = Engine::open_workspace(root_ / "ws").value();
  auto b = page_board(engine_->store());
  EXPECT_TRUE(b.target.is_null());
  EXPECT_EQ(b.both, (std::vector<Json>{kSquare, kTwo}));

  // And back: the first is written, the second stays.
  ASSERT_TRUE(save(kTwo).ok());
  ASSERT_TRUE(page_board(engine_->store()).both.empty());
  blocked(own, [&] { EXPECT_FALSE(save(kSquare).ok()); });
  b = page_board(engine_->store());
  EXPECT_EQ(b.both, (std::vector<Json>{kSquare, kTwo}));
  ASSERT_TRUE(save(kSquare).ok());  // answered
  EXPECT_EQ(page_board(engine_->store()).target, kSquare);
}

TEST_F(TwoSquareSizes, AFileThatCannotBeReadIsSaidAndKept) {
  const fs::path own = root_ / "ws" / "page_board.json";
  for (const std::string text : {std::string("{"), std::string("[]"), Json{{"schema", "mscal.page_board.v2"}, {"target", kTwo}}.dump(),
                                 Json{{"schema", "mscal.page_board.v1"}}.dump(),
                                 Json{{"schema", "mscal.page_board.v1"}, {"target", {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.03}}}}.dump()}) {
    std::ofstream(own) << text;
    const auto b = page_board(engine_->store());
    EXPECT_FALSE(b.unreadable.empty()) << text;
    EXPECT_TRUE(b.target.is_null() && b.both.empty()) << text;
    ASSERT_TRUE(save(nullptr).ok());  // no board said: the file is not touched
    EXPECT_EQ(read_file(own).value(), text);
  }
}

}  // namespace
}  // namespace mscal::engine
