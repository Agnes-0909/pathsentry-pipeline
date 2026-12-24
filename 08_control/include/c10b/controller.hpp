#pragma once

#include "c10b/protocol.hpp"
#include <chrono>
#include <memory>
#include <string>

namespace c10b {
struct Options {
    std::string port = "/dev/ttyACM0";
    double max_linear = 0.08;
    double max_angular = 0.30;
    std::chrono::milliseconds command_timeout{250};
    std::chrono::milliseconds feedback_timeout{250};
};

struct Status {
    Feedback feedback{};
    std::uint64_t frames = 0, rejected = 0;
    std::int64_t age_ms = -1;
    bool connected = false, ready = false, armed = false, stopped = false;
    std::string reason = "waiting";
};

// Owns one Linux serial port. Commands expire unless the caller refreshes them.
// Methods are thread-safe. Never run another driver on the same port.
class Controller {
public:
    explicit Controller(Options options = {});
    ~Controller();
    Controller(const Controller&) = delete;
    Controller& operator=(const Controller&) = delete;

    Status status() const;
    // Wait for five fresh, stationary frames with the physical switch ON.
    bool wait_ready(std::chrono::milliseconds timeout = std::chrono::milliseconds{3000}) const;
    // Requires five consecutive stationary, enabled feedback frames.
    void arm();
    // Throws on invalid, out-of-range, expired or disarmed commands.
    void set_velocity(double linear, double angular = 0);
    // Send zero and disarm. A new arm() is required before moving again.
    void stop() noexcept;
    // Check disarmed state and eight consecutive zero-speed frames since stop().
    bool wait_stopped(std::chrono::milliseconds timeout = std::chrono::milliseconds{3000}) const;
    void close() noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
