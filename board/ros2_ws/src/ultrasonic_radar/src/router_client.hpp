#pragma once

#include <msgpack.hpp>

#include <cstdint>
#include <string>
#include <vector>

// Arduino Router Unix 소켓에서 단일 동기 MessagePack-RPC 호출을 수행한다.
namespace radar {

class RouterClient {
public:
  RouterClient(std::string path, int timeout_ms);
  ~RouterClient();
  RouterClient(const RouterClient &) = delete;
  RouterClient & operator=(const RouterClient &) = delete;

  // 반환 객체의 수명은 MessagePack 결과를 해석할 때까지 유지한다.
  msgpack::object_handle call(const std::string & method, const std::vector<std::int32_t> & args);

private:
  void close_connection();
  std::string path_;
  int timeout_ms_;
  int fd_ = -1;
  std::uint32_t message_id_ = 0;
};

template<class Array>
Array decode_array(const msgpack::object_handle & response) {
  const auto & value = response.get();
  if (value.type != msgpack::type::ARRAY || value.via.array.size != Array{}.size()) {
    throw std::runtime_error("invalid MessagePack result array length");
  }
  Array result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = value.via.array.ptr[i].as<typename Array::value_type>();
  }
  return result;
}

}  // namespace radar
