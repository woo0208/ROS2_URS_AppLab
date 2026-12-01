// Non-blocking CSV writer: rows are queued and written by a background thread, so ROS
// callbacks never wait for the disk. Files are created exclusively (O_EXCL) and are never
// overwritten; an existing name gets a numeric suffix.
#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace radar_ros2_pc {

// Quotes a CSV field when needed (RFC 4180).
std::string csv_escape(const std::string &field);
std::string csv_join(const std::vector<std::string> &fields);

// Returns "<dir>/<stem>_<run_tag>.csv", or with "_1", "_2" ... appended until the name is free.
// Creates the file exclusively and returns its path; throws std::runtime_error on failure.
std::string create_unique_csv(const std::string &directory, const std::string &stem, const std::string &run_tag);

// Local-time tag such as 20261201-114500.
std::string make_run_tag();

class AsyncCsvWriter {
public:
  AsyncCsvWriter(const std::string &path, const std::vector<std::string> &header,
                 std::size_t max_queued_rows = 20000);
  ~AsyncCsvWriter();
  AsyncCsvWriter(const AsyncCsvWriter &) = delete;
  AsyncCsvWriter &operator=(const AsyncCsvWriter &) = delete;

  // Never blocks on I/O. Returns false (and counts a drop) if the queue is full.
  bool write_row(const std::vector<std::string> &fields);
  // Blocks until every queued row is on disk (used at shutdown and in tests).
  void flush();

  const std::string &path() const { return path_; }
  std::size_t rows_written() const;
  std::size_t rows_dropped() const;

private:
  void run();

  std::string path_;
  std::FILE *file_ = nullptr;
  std::size_t max_queued_rows_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::condition_variable flushed_cv_;
  std::deque<std::string> queue_;
  bool stop_ = false;
  bool busy_ = false;
  std::size_t rows_written_ = 0;
  std::size_t rows_dropped_ = 0;
  std::thread thread_;
};

}  // namespace radar_ros2_pc
