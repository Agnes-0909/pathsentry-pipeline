#include <c10b/protocol.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace c10b {
namespace {
std::uint8_t checksum(const std::uint8_t* p, std::size_t n) {
    std::uint8_t x = 0;
    while (n--) x ^= *p++;
    return x;
}
void pack(std::uint8_t* p, double value) {
    if (!std::isfinite(value) || value < -32.768 || value > 32.767)
        throw std::invalid_argument("velocity outside signed 16-bit range");
    auto bits = static_cast<std::uint16_t>(std::lround(value * 1000.0));
    p[0] = static_cast<std::uint8_t>(bits >> 8);
    p[1] = static_cast<std::uint8_t>(bits);
}
std::int16_t unpack(const std::uint8_t* p) {
    const int bits = p[0] * 256 + p[1];
    return static_cast<std::int16_t>(bits > 32767 ? bits - 65536 : bits);
}
}

Command encode(Velocity velocity) {
    Command frame{};
    frame[0] = 0x7b;
    pack(&frame[3], velocity.linear);
    pack(&frame[7], velocity.angular);
    frame[9] = checksum(frame.data(), 9);
    frame[10] = 0x7d;
    return frame;
}

std::optional<Feedback> Decoder::push(std::uint8_t byte) {
    if (used_ == 0 && byte != 0x7b) return {};
    buf_[used_++] = byte;
    if (used_ < buf_.size()) return {};
    if (buf_[1] > 1 || buf_[23] != 0x7d || checksum(buf_.data(), 22) != buf_[22]) {
        ++rejected_;
        // A 0x7b inside the payload is legal. Only resync after checking the entire frame.
        auto next = std::find(buf_.begin()+1, buf_.end(), 0x7b);
        used_ = static_cast<std::size_t>(buf_.end() - next);
        std::copy(next, buf_.end(), buf_.begin());
        return {};
    }
    used_ = 0;
    Feedback f;
    f.enabled = buf_[1] == 0;
    f.velocity = {unpack(&buf_[2])/1000., unpack(&buf_[6])/1000.};
    f.lateral = unpack(&buf_[4])/1000.;
    for (int i = 0; i < 3; ++i) {
        f.acceleration_raw[i] = unpack(&buf_[8 + i*2]);
        f.gyro_raw[i] = unpack(&buf_[14 + i*2]);
    }
    f.voltage_raw = static_cast<std::uint16_t>(buf_[20] * 256u + buf_[21]);
    return f;
}
}
