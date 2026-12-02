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

// 쉼표·따옴표·줄바꿈이 있으면 전체를 따옴표로 감싸고, 안쪽 따옴표는 두 번 씀 (표준 CSV 규칙)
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
  // O_EXCL: 같은 이름 파일이 이미 있으면 만들기 실패 -> 다음 번호(_1, _2 ...)로 다시 시도. 덮어쓰기 불가능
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
  // 이어쓰기 모드로 엶: 혹시 기존 파일이 넘어와도 내용이 지워지지 않음
  file_ = std::fopen(path.c_str(), "a");
  if (!file_) {
    throw std::runtime_error("cannot open CSV '" + path + "': " + std::strerror(errno));
  }
  // 빈 파일이면 첫 줄에 열 이름(헤더)을 씀
  if (std::ftell(file_) == 0) {
    const std::string line = csv_join(header) + "\n";
    std::fwrite(line.data(), 1, line.size(), file_);
    std::fflush(file_);
  }
  thread_ = std::thread(&AsyncCsvWriter::run, this);
}

// 종료할 때: 남은 줄을 모두 쓴 뒤 스레드를 멈추고 파일을 닫음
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

// 백그라운드 스레드: 대기열에 줄이 생기면 한꺼번에 꺼내서 파일에 씀
// (파일에 쓰는 동안에는 잠금을 풀어서, 그 사이에도 새 줄을 대기열에 넣을 수 있음)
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
    std::fflush(file_);  // 묶음마다 디스크에 확실히 저장 -> 프로그램이 갑자기 꺼져도 데이터가 남음
    lock.lock();
    rows_written_ += batch.size();
    busy_ = false;
    flushed_cv_.notify_all();
  }
  flushed_cv_.notify_all();
}

}  // namespace radar_ros2_pc
