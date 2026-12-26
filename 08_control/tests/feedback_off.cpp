// Attended OFF test only. Exclusive, receive-only serial log, never send a command.
#include "../src/serial_port.hpp"
#include <array>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <stdexcept>

namespace {
volatile std::sig_atomic_t done = 0;
void finish(int) { done = 1; }

void identify(const char* field, const char* expected) {
  std::ifstream in(std::string("/sys/class/tty/ttyACM0/device/../") + field);
  std::string value;
  if (!(in >> value) || value != expected) throw std::runtime_error("wrong C10B USB identity");
}
}

int main(int argc, char** argv) try {
  if (argc != 2 || std::string(argv[1]) != "--attended-off")
    throw std::runtime_error("requires --attended-off");
  identify("idVendor", "1a86");
  identify("idProduct", "55d4");
  identify("serial", "0002");
  std::signal(SIGINT, finish);
  std::signal(SIGTERM, finish);
  c10b::detail::Port port;
  port.open("/dev/ttyACM0");
  c10b::Decoder decoder;
  std::array<uint8_t,24> frame{};
  size_t pos = 0, frames = 0;
  using namespace std::chrono;
  auto start = steady_clock::now(), last = start;
  std::puts("rx_ns,raw_hex,linear_mps,lateral_mps,yaw_radps");
  while (!done && steady_clock::now() - start < seconds(240)) {
    pollfd ready{port.fd(), POLLIN, 0};
    int rc = ::poll(&ready, 1, 40);
    if (rc < 0 && errno == EINTR) continue;
    if (rc < 0 || ready.revents & (POLLERR | POLLHUP | POLLNVAL))
      throw std::runtime_error("serial poll");
    if (steady_clock::now() - last > (frames ? milliseconds(500) : milliseconds(3500)))
      throw std::runtime_error("feedback timed out");
    if (!rc) continue;
    uint8_t buf[128];
    auto n = ::read(port.fd(), buf, sizeof buf);
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (n <= 0) throw std::runtime_error("serial read");
    for (int i = 0; i < n; ++i) {
      frame[pos] = buf[i];
      pos = (pos + 1) % frame.size();
      auto feedback = decoder.push(buf[i]);
      if (decoder.rejected()) throw std::runtime_error("invalid frame");
      if (!feedback) continue;
      if (feedback->enabled) throw std::runtime_error("physical switch must remain OFF");
      ++frames;
      last = steady_clock::now();
      auto stamp = duration_cast<nanoseconds>(system_clock::now().time_since_epoch());
      std::printf("%lld,", static_cast<long long>(stamp.count()));
      for (size_t k = 0; k < frame.size(); ++k)
        std::printf("%02x", unsigned(frame[(pos + k) % frame.size()]));
      std::printf(",%.3f,%.3f,%.3f\n", feedback->velocity.linear, feedback->lateral,
                  feedback->velocity.angular);
      if (std::fflush(stdout)) throw std::runtime_error("write log");
    }
  }
  std::fprintf(stderr, "OFF frames=%zu rejected=0\n", frames);
  return frames >= 12 ? 0 : 1;
} catch (const std::exception& ex) {
  std::fprintf(stderr, "FAIL %s\n", ex.what());
  return 1;
}
