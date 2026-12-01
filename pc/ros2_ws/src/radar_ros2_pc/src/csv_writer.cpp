#include "radar_ros2_pc/csv_writer.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <stdexcept>

namespace radar_ros2_pc {

std::string csv_escape(const std::string &field) {
  if (field.find_first_of(",\"\r\n") == std::string::npos) return field;
  std::string out = "\"";
  for (char c : field) {
    if (c == '"') out += '"';
    out += c;
  }
  out += '"';
  return out;
}

std::string csv_join(const std::vector<std::string> &fields) {
  std::string line;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    if (i) line += ',';
    line += csv_escape(fields[i]);
  }
  return line;
}

std::string make_run_tag() {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d-%H%M%S", &local);
  return buf;
}

std::string create_unique_csv(const std::string &directory, const std::string &stem, const std::string &run_tag) {
  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  if (ec) {
    throw std::runtime_error("cannot create CSV directory '" + directory + "': " + ec.message());
  }
  for (int n = 0; n < 1000; ++n) {
    std::string name = stem + "_" + run_tag + (n ? "_" + std::to_string(n) : "") + ".csv";
    const std::string path = (std::filesystem::path(directory) / name).string();
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd >= 0) {
      ::close(fd);
      return path;
    }
    if (errno != EEXIST) {
      throw std::runtime_error("cannot create '" + path + "': " + std::strerror(errno));
    }
  }
  throw std::runtime_error("no free CSV file name for " + stem + " in " + directory);
}

AsyncCsvWriter::AsyncCsvWriter(const std::string &path, const std::vector<std::string> &header,
                               std::size_t max_queued_rows)
    : path_(path), max_queued_rows_(max_queued_rows) {
  // Append mode: even if the caller passes an existing file, nothing is truncated.
  file_ = std::fopen(path.c_str(), "a");
  if (!file_) {
    throw std::runtime_error("cannot open CSV '" + path + "': " + std::strerror(errno));
  }
  if (std::ftell(file_) == 0) {
    const std::string line = csv_join(header) + "\n";
    std::fwrite(line.data(), 1, line.size(), file_);
    std::fflush(file_);
  }
  thread_ = std::thread(&AsyncCsvWriter::run, this);
}

AsyncCsvWriter::~AsyncCsvWriter() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  if (file_) std::fclose(file_);
}

bool AsyncCsvWriter::write_row(const std::vector<std::string> &fields) {
  std::string line = csv_join(fields) + "\n";
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= max_queued_rows_) {
      ++rows_dropped_;
      return false;
    }
    queue_.push_back(std::move(line));
  }
  cv_.notify_one();
  return true;
}

void AsyncCsvWriter::flush() {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.notify_one();
  flushed_cv_.wait(lock, [this] { return queue_.empty() && !busy_; });
}

std::size_t AsyncCsvWriter::rows_written() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return rows_written_;
}

std::size_t AsyncCsvWriter::rows_dropped() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return rows_dropped_;
}

void AsyncCsvWriter::run() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
    if (queue_.empty() && stop_) break;
    std::deque<std::string> batch;
    batch.swap(queue_);
    busy_ = true;
    lock.unlock();
    for (const auto &line : batch) {
      std::fwrite(line.data(), 1, line.size(), file_);
    }
    std::fflush(file_);  // one flush per batch keeps data on disk if the process is killed
    lock.lock();
    rows_written_ += batch.size();
    busy_ = false;
    flushed_cv_.notify_all();
  }
  flushed_cv_.notify_all();
}

}  // namespace radar_ros2_pc
