#pragma once
#include <atomic>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <openssl/ssl.h>

namespace fleet {
using Clock = std::chrono::steady_clock;
struct Network {
  std::string host, port, ca, certificate, key, car;
};
class Tls {
public:
  Tls(const Network &, const std::atomic_bool &running);
  ~Tls();
  Tls(const Tls &) = delete;
  Tls &operator=(const Tls &) = delete;
  void read(void *, size_t, std::chrono::seconds timeout=std::chrono::seconds(30));
  void write(const void *, size_t);
  void send_frame(const std::string &);
  std::string read_frame(std::chrono::seconds timeout=std::chrono::seconds(30));
private:
  void wait(short, Clock::time_point);
  void transfer(void *, size_t, bool, std::chrono::seconds);
  void reset() noexcept;
  const std::atomic_bool &running_;
  int fd_ = -1;
  SSL_CTX *ctx_ = nullptr;
  SSL *ssl_ = nullptr;
};

class Digest {
public:
  Digest();
  ~Digest();
  Digest(const Digest &) = delete;
  Digest &operator=(const Digest &) = delete;
  void add(const void *, size_t);
  std::string finish();
private:
  EVP_MD_CTX *ctx_;
};
std::string base64(const unsigned char *, size_t);
int64_t wall_ms();
}
