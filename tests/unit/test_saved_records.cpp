// Without a board of two square sizes every record is written byte for byte as before there was such a board (ADR-0013): against files that the
// program of 29cfec7 wrote from the same inputs, tests/fixtures/saved_records/README.md.

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <sstream>

#include "mscal/core/ids.hpp"
#include "mscal/store/workspace_store.hpp"
#include "tree_path.hpp"

namespace mscal::store {
namespace {

namespace fs = std::filesystem;

const fs::path kSaved = fs::path(mscal::testing::tree_path(MSCAL_FIXTURES_DIR)) / "saved_records";

std::string text_of(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

class SavedRecords : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_saved_" + new_id("t"));
    ASSERT_TRUE(WorkspaceStore::create(root_, {}).ok());
  }
  void TearDown() override {
    store_.reset();
    fs::remove_all(root_);
  }
  void put(const std::string& in, const fs::path& at) {
    fs::create_directories((root_ / at).parent_path());
    fs::copy_file(kSaved / "in" / in, root_ / at, fs::copy_options::overwrite_existing);
  }
  void open() {
    auto s = WorkspaceStore::open(root_);
    ASSERT_TRUE(s.ok()) << s.error().to_string();
    store_ = std::move(s).value();
  }
  void same(const std::string& name, const fs::path& written) {
    if (const char* to = std::getenv("MSCAL_WRITE_SAVED_RECORDS")) {
      fs::create_directories(to);
      fs::copy_file(root_ / written, fs::path(to) / name, fs::copy_options::overwrite_existing);
      return;
    }
    const std::string before = text_of(kSaved / "expected" / name);
    ASSERT_FALSE(before.empty()) << name;
    EXPECT_EQ(text_of(root_ / written), before) << name;
  }
  fs::path root_;
  std::unique_ptr<WorkspaceStore> store_;
};

TEST_F(SavedRecords, ATaskIsWrittenAsBefore) {
  for (const std::string v : {"v1", "v2"}) put("task_" + v + ".json", "tasks/tsk_" + v + ".json");
  open();
  for (const std::string v : {"v1", "v2"}) {
    const auto t = store_->task("tsk_" + v);
    ASSERT_TRUE(t.ok()) << t.error().to_string();
    ASSERT_TRUE(store_->save_task(t.value()).ok());
    same("task_" + v + ".json", "tasks/tsk_" + v + ".json");
  }
}

TEST_F(SavedRecords, ARunIsWrittenAndSealedAsBefore) {
  open();
  for (const std::string v : {"v1", "v2"}) {
    const std::string id = "run_" + v;
    put(id + ".json", "runs/" + id + ".partial/run.json");  // begun by an older program, and still open
    const auto r = store_->run(id);
    ASSERT_TRUE(r.ok()) << r.error().to_string();
    ASSERT_TRUE(store_->update_running(r.value()).ok());
    same(id + "_running.json", "runs/" + id + ".partial/run.json");
    ASSERT_TRUE(store_->seal_run(r.value()).ok());
    same(id + "_sealed.json", "runs/" + id + "/run.json");
  }
}

TEST_F(SavedRecords, TheOtherRecordsAreWrittenAsBefore) {
  put("workspace_v1.json", "workspace.json");
  put("dataset_v1.json", "datasets/read.json");
  put("params_v1.json", "params/read.json");
  put("validation_v1.json", "validations/read.json");
  open();
  ASSERT_TRUE(store_->save_workspace(store_->workspace()).ok());
  same("workspace_v1.json", "workspace.json");
  ASSERT_TRUE(store_->add_dataset(store_->dataset("read").value()).ok());
  same("dataset_v1.json", "datasets/dat_a.json");
  ASSERT_TRUE(store_->add_parameters(store_->parameters("read").value()).ok());
  same("params_v1.json", "params/par_a.json");
  ASSERT_TRUE(store_->add_validation(store_->validation("read").value()).ok());
  same("validation_v1.json", "validations/val_a.json");
}

}  // namespace
}  // namespace mscal::store
