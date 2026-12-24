#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace c10b {
struct Velocity {
    double linear = 0;  // m/s, forward positive
    double angular = 0; // rad/s, positive yaw
};

struct Feedback {
    bool enabled = false;
    Velocity velocity{};
    double lateral = 0;
    std::array<std::int16_t, 3> acceleration_raw{}, gyro_raw{};
    std::uint16_t voltage_raw = 0; // C10B wraps the voltage field. Not millivolts.
};

using Command = std::array<std::uint8_t, 11>;
Command encode(Velocity velocity);

class Decoder {
public:
    std::optional<Feedback> push(std::uint8_t byte);
    std::uint64_t rejected() const noexcept { return rejected_; }
private:
    std::array<std::uint8_t,24> buf_{};
    std::size_t used_ = 0;
    std::uint64_t rejected_ = 0;
};
}
