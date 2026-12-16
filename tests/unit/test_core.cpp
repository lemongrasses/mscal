#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <set>
#include <thread>

#include "mscal/core/fs.hpp"
#include "mscal/core/hash.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/core/result.hpp"
#include "mscal/core/time.hpp"

namespace mscal {
namespace {

fs::path temp_dir(const std::string& name) {
  fs::path d = fs::temp_directory_path() / ("mscal_test_" + name + "_" + new_id("t"));
  fs::create_directories(d);
  return d;
}

TEST(Hash, Sha256KnownVectors) {
  EXPECT_EQ(sha256_hex(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(sha256_hex("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  Sha256 inc;  // same as one-shot when fed in pieces
  inc.update("a");
  inc.update("bc");
  EXPECT_EQ(inc.hex_digest(), sha256_hex("abc"));
}

TEST(Hash, Crc32KnownVector) {
  EXPECT_EQ(crc32("123456789"), 0xCBF43926u);
  EXPECT_EQ(crc32(""), 0u);
}

TEST(Ids, FormatAndUniqueness) {
  std::set<std::string> seen;
  for (int i = 0; i < 1000; ++i) {
    const std::string id = new_id("run");
    EXPECT_TRUE(is_valid_id(id, "run")) << id;
    EXPECT_TRUE(seen.insert(id).second);
  }
  EXPECT_FALSE(is_valid_id("run_short", "run"));
  EXPECT_FALSE(is_valid_id(new_id("val"), "run"));
}

TEST(Ids, SortByCreationTime) {
  const std::string a = new_id("x");
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  const std::string b = new_id("x");
  EXPECT_LT(a.substr(2, 10), b.substr(2, 10));
}

TEST(Result, ValueAndError) {
  Result<int> good = 7;
  ASSERT_TRUE(good.ok());
  EXPECT_EQ(good.value(), 7);
  Result<int> bad = make_error("x.y", "nope");
  EXPECT_FALSE(bad.ok());
  EXPECT_EQ(bad.error().code, "x.y");
  EXPECT_THROW((void)bad.value(), std::logic_error);
}

TEST(Fs, AtomicWriteReplacesContent) {
  const fs::path d = temp_dir("atomic");
  const fs::path f = d / "a.json";
  ASSERT_TRUE(write_file_atomic(f, "one").ok());
  ASSERT_TRUE(write_file_atomic(f, "two").ok());
  EXPECT_EQ(read_file(f).value(), "two");
  // No temp files left behind.
  int count = 0;
  for (const auto& e : fs::directory_iterator(d)) { (void)e; ++count; }
  EXPECT_EQ(count, 1);
  fs::remove_all(d);
}

TEST(Fs, WriteNewRefusesOverwrite) {
  const fs::path d = temp_dir("new");
  const fs::path f = d / "r.json";
  ASSERT_TRUE(write_file_new(f, "first").ok());
  const Status again = write_file_new(f, "second");
  ASSERT_FALSE(again.ok());
  EXPECT_EQ(again.error().code, "store.immutable");
  EXPECT_EQ(read_file(f).value(), "first");
  fs::remove_all(d);
}

TEST(Fs, AppendLine) {
  const fs::path d = temp_dir("append");
  const fs::path f = d / "log.jsonl";
  ASSERT_TRUE(append_line_durable(f, "a").ok());
  ASSERT_TRUE(append_line_durable(f, "b").ok());
  EXPECT_EQ(read_file(f).value(), "a\nb\n");
  fs::remove_all(d);
}

TEST(Fs, LockIsExclusive) {
  const fs::path d = temp_dir("lock");
  auto first = FileLock::acquire(d / ".lock");
  ASSERT_TRUE(first.ok());
  auto second = FileLock::acquire(d / ".lock");
  ASSERT_FALSE(second.ok());
  EXPECT_EQ(second.error().code, "store.locked");
  { FileLock released = std::move(first).value(); }  // destructor releases
  EXPECT_TRUE(FileLock::acquire(d / ".lock").ok());
  fs::remove_all(d);
}

TEST(Time, Iso8601Shape) {
  const std::string t = utc_now_iso8601();
  ASSERT_EQ(t.size(), 24u);
  EXPECT_EQ(t[10], 'T');
  EXPECT_EQ(t.back(), 'Z');
}

// Numbers read out of data: the whole string, or nothing. std::stoll's out_of_range aborted mscal
// on a 20-digit image file name and on an npy header claiming 1e23 rows (KI-10).
TEST(Parse, WholeStringOrNothing) {
  EXPECT_EQ(parse_int64("0"), 0);
  EXPECT_EQ(parse_int64("9223372036854775807"), 9223372036854775807LL);
  EXPECT_EQ(parse_int64("-9223372036854775808"), std::numeric_limits<std::int64_t>::min());
  EXPECT_EQ(parse_int64("1600000000000000123"), 1600000000000000123LL);
  EXPECT_FALSE(parse_int64("9223372036854775808").has_value());   // one past the top
  EXPECT_FALSE(parse_int64("99999999999999999999").has_value());  // 20 digits: the crash
  EXPECT_FALSE(parse_int64("").has_value());
  EXPECT_FALSE(parse_int64(" 1").has_value());
  EXPECT_FALSE(parse_int64("1 ").has_value());
  EXPECT_FALSE(parse_int64("1.0").has_value());
  EXPECT_FALSE(parse_int64("1e9").has_value());
  EXPECT_FALSE(parse_int64("0x10").has_value());
  EXPECT_FALSE(parse_int64("+1").has_value());
  EXPECT_FALSE(parse_int64("nan").has_value());

  EXPECT_EQ(parse_uint64("18446744073709551615"), 18446744073709551615ULL);
  EXPECT_FALSE(parse_uint64("18446744073709551616").has_value());
  EXPECT_FALSE(parse_uint64("-1").has_value());
  EXPECT_FALSE(parse_uint64("99999999999999999999999").has_value());
}

}  // namespace
}  // namespace mscal
