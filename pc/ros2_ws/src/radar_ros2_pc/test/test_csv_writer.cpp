// 21 (unit part). CSV header, escaping, non-destructive file naming and async writing.
#include <gtest/gtest.h>

#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "radar_ros2_pc/csv_writer.hpp"

using namespace radar_ros2_pc;
namespace fs = std::filesystem;

namespace {
fs::path temp_dir() {
  auto p = fs::temp_directory_path() / ("radar_csv_test_" + std::to_string(::getpid()) + "_" +
                                        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(p);
  return p;
}

std::vector<std::string> read_lines(const std::string &path) {
  std::ifstream in(path);
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(in, line)) lines.push_back(line);
  return lines;
}
}  // namespace

TEST(Csv, Escape) {
  EXPECT_EQ(csv_escape("abc"), "abc");
  EXPECT_EQ(csv_escape("a,b"), "\"a,b\"");
  EXPECT_EQ(csv_escape("say \"hi\""), "\"say \"\"hi\"\"\"");
  EXPECT_EQ(csv_join({"1", "", "x,y"}), "1,,\"x,y\"");
}

TEST(Csv, HeaderRowsAndEmptyInvalidDistance) {
  const auto dir = temp_dir();
  const std::string path = create_unique_csv(dir.string(), "radar_summary", "T1");
  {
    AsyncCsvWriter w(path, {"scan_id", "minimum_distance_m", "risk_level"});
    EXPECT_TRUE(w.write_row({"1", "0.512", "WARNING"}));
    EXPECT_TRUE(w.write_row({"2", "", "UNKNOWN"}));  // invalid minimum distance stays empty, not 0
    w.flush();
    EXPECT_EQ(w.rows_written(), 2u);
  }
  const auto lines = read_lines(path);
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_EQ(lines[0], "scan_id,minimum_distance_m,risk_level");
  EXPECT_EQ(lines[1], "1,0.512,WARNING");
  EXPECT_EQ(lines[2], "2,,UNKNOWN");
  fs::remove_all(dir);
}

TEST(Csv, RepeatedRunsNeverOverwrite) {
  const auto dir = temp_dir();
  const std::string a = create_unique_csv(dir.string(), "radar_raw", "SAME");
  {
    AsyncCsvWriter w(a, {"h"});
    w.write_row({"first-run"});
  }
  const std::string b = create_unique_csv(dir.string(), "radar_raw", "SAME");
  const std::string c = create_unique_csv(dir.string(), "radar_raw", "SAME");
  EXPECT_NE(a, b);
  EXPECT_NE(b, c);
  EXPECT_EQ(fs::path(b).filename().string(), "radar_raw_SAME_1.csv");
  EXPECT_EQ(fs::path(c).filename().string(), "radar_raw_SAME_2.csv");
  // Reopening an existing file appends and does not repeat the header.
  {
    AsyncCsvWriter w(a, {"h"});
    w.write_row({"second-run"});
  }
  const auto lines = read_lines(a);
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_EQ(lines[0], "h");
  EXPECT_EQ(lines[1], "first-run");
  EXPECT_EQ(lines[2], "second-run");
  fs::remove_all(dir);
}

TEST(Csv, WriteRowDoesNotBlockAndBoundsQueue) {
  const auto dir = temp_dir();
  const std::string path = create_unique_csv(dir.string(), "radar_raw", "Q");
  AsyncCsvWriter w(path, {"n"}, 1000000);
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 20000; ++i) w.write_row({std::to_string(i)});
  const auto enqueue_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
  w.flush();
  EXPECT_EQ(w.rows_written(), 20000u);
  EXPECT_LT(enqueue_ms, 2000);
  EXPECT_EQ(read_lines(path).size(), 20001u);

  const std::string small = create_unique_csv(dir.string(), "radar_raw", "SMALL");
  AsyncCsvWriter tiny(small, {"n"}, 1);
  int accepted = 0;
  for (int i = 0; i < 1000; ++i) accepted += tiny.write_row({std::to_string(i)}) ? 1 : 0;
  tiny.flush();
  EXPECT_EQ(tiny.rows_written() + tiny.rows_dropped(), 1000u);
  EXPECT_EQ(static_cast<int>(tiny.rows_written()), accepted);
  fs::remove_all(dir);
}

TEST(Csv, UnwritableDirectoryThrows) {
  EXPECT_THROW(create_unique_csv("/proc/radar_cannot_create_here", "x", "y"), std::runtime_error);
}
