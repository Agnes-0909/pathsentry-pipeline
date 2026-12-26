// Attended, wheels lifted and motor switch OFF. No ROS, no arm or motion command.
#include "../src/serial_port.hpp"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <stdexcept>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

void check(bool ok, const char *why) {
    if (!ok) throw std::runtime_error(why);
}

void identify(const char *field, const char *expected) {
    std::ifstream in(std::string("/sys/class/tty/ttyACM0/device/../")+field);
    std::string value;
    check((in >> value) && value == expected, "wrong or missing USB device");
}

class Probe {
    c10b::detail::Port port;
    c10b::Decoder decoder;
    Clock::time_point last{};
public:
    Probe() {
        identify("idVendor", "1a86");
        identify("idProduct", "55d4");
        identify("serial", "0002");
        port.open("/dev/ttyACM0");
    }

    void phase(const char *label, std::chrono::milliseconds duration, bool tx) {
        constexpr c10b::Command zero{0x7b,0,0,0,0,0,0,0,0,0x7b,0x7d};
        const auto start = Clock::now();
        auto next = start;
        int frames = 0, sent = 0;
        Clock::duration max_gap{};
        while (Clock::now()-start < duration) {
            auto now = Clock::now();
            if (last != Clock::time_point{}) check(now-last < 200ms, "feedback gap");
            if (tx && now >= next) {
                check(last != Clock::time_point{} && port.send(zero), "zero send");
                ++sent;
                next = now+50ms;
            }
            pollfd p{port.fd(), POLLIN, 0};
            int result = ::poll(&p, 1, 3);
            if (result < 0 && errno == EINTR) continue;
            check(result >= 0 && !(p.revents & (POLLERR|POLLHUP|POLLNVAL)), "poll");
            if (!(p.revents & POLLIN)) continue;
            uint8_t buf[256];
            auto n = ::read(port.fd(), buf, sizeof buf);
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
            check(n > 0, "read");
            for (int i=0; i<n; ++i) {
                const auto f = decoder.push(buf[i]);
                check(!decoder.rejected(), "invalid feedback");
                if (!f) continue;
                check(!f->enabled && !f->velocity.linear && !f->velocity.angular && !f->lateral,
                      "expected motor OFF and zero velocity");
                now = Clock::now();
                if (last != Clock::time_point{}) max_gap = std::max(max_gap, now-last);
                last = now;
                ++frames;
            }
        }
        std::printf("%s ms=%lld zero_tx=%d off_zero_rx=%d max_gap_ms=%.2f\n", label,
            static_cast<long long>(duration.count()), sent, frames,
            std::chrono::duration<double,std::milli>(max_gap).count());
        check(frames >= 12 && max_gap < 200ms && (!tx || sent >= 18), "insufficient samples");
    }
};
}
int main(int argc, char **argv) try {
    check(argc == 2 && std::string(argv[1]) == "--attended-off", "requires --attended-off");
    Probe probe;
    probe.phase("listen", 3000ms, false);
    probe.phase("zero", 1000ms, true);
    probe.phase("silent", 3000ms, false);
    probe.phase("resume", 1000ms, true);
    std::puts("PASS motor OFF, zero speed, feedback only during TX gap");
    return 0;
} catch (const std::exception &e) {
    std::fprintf(stderr, "FAIL %s\n",e.what());
    return 1;
}
