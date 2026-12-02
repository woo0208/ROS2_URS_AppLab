// 기다리지 않는 CSV 저장 부품.
// 저장할 줄을 대기열에 넣기만 하면 별도 스레드가 디스크에 씁니다. 그래서 ROS 처리가 디스크 때문에 느려지지 않습니다.
// 파일은 "이미 있으면 실패"(O_EXCL) 방식으로 새로 만들어 기존 파일을 절대 덮어쓰지 않으며,
// 이름이 겹치면 뒤에 숫자(_1, _2 ...)를 붙입니다.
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

// 쉼표·따옴표·줄바꿈이 들어 있는 값을 표준 CSV 규칙(RFC 4180)대로 따옴표로 감쌉니다.
std::string csv_escape(const std::string &field);
// 여러 값을 쉼표로 이어 CSV 한 줄로 만듭니다.
std::string csv_join(const std::vector<std::string> &fields);

// "<폴더>/<이름>_<실행시각>.csv" 파일을 새로 만들고 경로를 돌려줍니다.
// 이름이 이미 있으면 "_1", "_2" ... 를 붙여 빈 이름을 찾습니다. 만들 수 없으면 std::runtime_error.
std::string create_unique_csv(const std::string &directory, const std::string &stem, const std::string &run_tag);

// 파일 이름에 붙일 현재 시각 문자열 (예: 20261201-114500).
std::string make_run_tag();

// 백그라운드 스레드로 CSV를 쓰는 저장기. 대기열은 최대 20,000줄.
class AsyncCsvWriter {
public:
  AsyncCsvWriter(const std::string &path, const std::vector<std::string> &header,
                 std::size_t max_queued_rows = 20000);
  ~AsyncCsvWriter();
  AsyncCsvWriter(const AsyncCsvWriter &) = delete;
  AsyncCsvWriter &operator=(const AsyncCsvWriter &) = delete;

  // 디스크를 기다리지 않고 즉시 돌아옵니다. 대기열이 가득 차면 false를 돌려주고 버린 줄 수를 셉니다.
  bool write_row(const std::vector<std::string> &fields);
  // 대기열의 모든 줄이 디스크에 써질 때까지 기다립니다 (종료할 때와 시험에서 사용).
  void flush();

  const std::string &path() const { return path_; }
  std::size_t rows_written() const;
  std::size_t rows_dropped() const;

private:
  void run();  // 백그라운드 스레드가 실행하는 함수: 대기열에서 꺼내 파일에 씀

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
