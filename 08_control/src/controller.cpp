#include <c10b/controller.hpp>

#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace c10b {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
namespace {
constexpr auto interval = 50ms;
constexpr int stable_frames = 5;
constexpr int stopped_frames = 8;
const Command zero = encode({});

class Port {
    int fd_ = -1;
    bool exclusive_ = false;

    void check(int result, const char* what) {
        if (result < 0) throw std::system_error(errno, std::generic_category(), what);
    }
public:
    ~Port() { close(); }
    int fd() const { return fd_; }

    void open(const std::string& path) {
        fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        check(fd_, path.c_str());
        check(flock(fd_, LOCK_EX | LOCK_NB), "serial port locked");
        check(ioctl(fd_, TIOCEXCL), "exclusive serial access");
        exclusive_ = true;
        termios cfg{};
        check(tcgetattr(fd_, &cfg), "read serial settings");
        cfmakeraw(&cfg);
        cfg.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS | CSIZE | HUPCL);
        cfg.c_cflag |= CLOCAL | CREAD | CS8;
        cfg.c_iflag &= ~(IXON | IXOFF | IXANY);
        cfg.c_cc[VMIN] = 0;
        cfg.c_cc[VTIME] = 0;
        check(cfsetispeed(&cfg, B115200), "baud");
        check(cfsetospeed(&cfg, B115200), "baud");
        check(tcsetattr(fd_, TCSANOW, &cfg), "set serial settings");
        // The CH9102 control lines also operate BOOT0 and NRST.
        int lines = TIOCM_DTR | TIOCM_RTS;
        int rc = ioctl(fd_, TIOCMBIC, &lines);
        if (rc < 0 && errno != ENOTTY) check(rc, "clear DTR/RTS");
        check(tcflush(fd_, TCIOFLUSH), "flush serial port");
    }

    bool send(const Command& command) noexcept {
        if (fd_ < 0) return false;
        std::size_t offset = 0;
        auto until = Clock::now()+10ms;
        while (offset < command.size() && Clock::now() < until) {
            const auto n = ::write(fd_, command.data()+offset, command.size()-offset);
            if (n > 0) offset += static_cast<std::size_t>(n);
            else if (n < 0 && errno == EINTR) continue;
            else if (n < 0 && errno == EAGAIN) {
                pollfd p{fd_, POLLOUT, 0};
                if (::poll(&p, 1, 3) <= 0) break;
            } else break;
        }
        return offset == command.size();
    }
    void close() noexcept {
        if (fd_ < 0) return;
        if (exclusive_) ioctl(fd_, TIOCNXCL);
        ::close(fd_);
        fd_ = -1;
    }
};

void validate(const Options& o) {
    if (o.port.empty() || !(o.max_linear > 0 && o.max_linear <= 32.767) ||
        !(o.max_angular > 0 && o.max_angular <= 32.767) ||
        o.command_timeout < 100ms || o.command_timeout > 1s ||
        o.feedback_timeout < 100ms || o.feedback_timeout > 1s)
        throw std::invalid_argument("invalid port, velocity limits or timeout (100..1000 ms)");
}
}

struct Controller::Impl {
    const Options options;
    Port port;
    Decoder decoder;
    mutable std::mutex mutex;
    std::condition_variable changed;
    std::mutex close_mutex;
    std::thread worker;
    Status state;
    Clock::time_point received{}, refreshed{}, next_tx{};
    Command target = zero;
    int stationary = 0;
    bool closing = false, fault = false;

    explicit Impl(Options o) : options(std::move(o)) {
        validate(options);
        port.open(options.port);
        worker = std::thread([this] { run(); });
    }

    // The following helpers run under mutex. Never send a copied command after disarm.
    void reset_stationary() {
        stationary = 0;
        state.ready = false;
    }

    void disarm(const char* reason) {
        reset_stationary();
        state.armed = false;
        state.reason = reason;
        target = zero;
        next_tx = {};
    }

    void failed() {
        fault = true;
        state.connected = state.ready = false;
        disarm("serial_error");
        port.send(zero);
        changed.notify_all();
    }

    void expire(Clock::time_point now) {
        if (state.connected && now - received >= options.feedback_timeout) {
            state.connected = false;
            disarm("feedback_timeout");
        }
        if (state.armed && target != zero && now - refreshed >= options.command_timeout)
            disarm("command_timeout");
    }

    void accept(const Feedback& f, Clock::time_point now) {
        if (!state.connected) state.reason = "disarmed";
        state.connected = true;
        received = now;
        if (state.feedback.enabled != f.enabled) reset_stationary();
        state.feedback = f;
        ++state.frames;
        if (!f.enabled) {
            if (state.armed || state.reason != "disabled") disarm("disabled");
        } else if (state.reason == "disabled") state.reason = "disarmed";
        if (target == zero && f.velocity.linear == 0 && f.velocity.angular == 0 && f.lateral == 0) {
            if (stationary < stopped_frames) ++stationary;
        } else stationary = 0;
        state.ready = f.enabled && stationary >= stable_frames;
    }

    bool stopped() const {
        return state.connected && !state.armed && stationary >= stopped_frames;
    }

    bool wait(bool for_ready, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex);
        const auto satisfied = [&] {
            expire(Clock::now());
            return for_ready ? state.ready : stopped();
        };
        changed.wait_for(lock, timeout, [&] { return closing || fault || satisfied(); });
        return !closing && !fault && satisfied();
    }

    void run() {
        for (;;) {
            pollfd p{port.fd(), POLLIN, 0};
            int rc = ::poll(&p, 1, 5);
            if (rc < 0 && errno == EINTR) continue;
            std::lock_guard<std::mutex> lock(mutex);
            if (closing || fault) return;
            if (rc < 0 || (p.revents & (POLLERR | POLLNVAL | POLLHUP))) {
                failed();
                return;
            }
            auto now = Clock::now();
            expire(now);
            if (p.revents & POLLIN) {
                std::uint8_t bytes[512];
                auto n = ::read(port.fd(), bytes, sizeof bytes);
                if (n < 0 && errno != EAGAIN && errno != EINTR) {
                    failed();
                    return;
                }
                for (ssize_t i=0; i<n; ++i) {
                    auto f = decoder.push(bytes[i]);
                    if (decoder.rejected() != state.rejected) {
                        state.rejected = decoder.rejected();
                        disarm("invalid_feedback");
                    }
                    if (f) accept(*f, now);
                }
                changed.notify_all();
            }
            if (now >= next_tx) {
                if (!port.send(target)) {
                    failed();
                    return;
                }
                next_tx = now + interval;
            }
        }
    }

    void stop_locked(const char* reason) {
        if (closing || fault) return;
        disarm(reason);
        if (!port.send(zero)) failed();
    }

    void close() noexcept {
        std::lock_guard<std::mutex> once(close_mutex);
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (closing) return;
            closing = true;
            disarm("closed");
            state.connected = state.ready = false;
            port.send(zero);
            changed.notify_all();
        }
        if (worker.joinable()) worker.join();
        for (int i=0; i<2; ++i) {
            std::this_thread::sleep_for(15ms);
            port.send(zero);
        }
        port.close();
    }
};

Controller::Controller(Options options) : impl_(std::make_unique<Impl>(std::move(options))) {}
Controller::~Controller() { close(); }
void Controller::close() noexcept { impl_->close(); }
void Controller::stop() noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->stop_locked("stopped");
}

Status Controller::status() const {
    auto& s = *impl_;
    std::lock_guard<std::mutex> lock(s.mutex);
    auto now = Clock::now();
    s.expire(now);
    auto out = s.state;
    out.stopped = s.stopped();
    if (out.frames) out.age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now-s.received).count();
    return out;
}

bool Controller::wait_ready(std::chrono::milliseconds timeout) const {
    return impl_->wait(true, timeout);
}
bool Controller::wait_stopped(std::chrono::milliseconds timeout) const {
    return impl_->wait(false, timeout);
}

void Controller::arm() {
    auto& s = *impl_;
    std::lock_guard<std::mutex> lock(s.mutex);
    s.expire(Clock::now());
    if (s.state.armed) return;
    if (!s.state.connected || !s.state.ready)
        throw std::runtime_error("need fresh, enabled, stationary feedback: " + s.state.reason);
    s.state.armed = true;
    s.state.reason = "armed";
}

void Controller::set_velocity(double linear, double angular) {
    auto& s = *impl_;
    std::lock_guard<std::mutex> lock(s.mutex);
    auto now = Clock::now();
    s.expire(now);
    if (!std::isfinite(linear) || !std::isfinite(angular) ||
        std::abs(linear) > s.options.max_linear || std::abs(angular) > s.options.max_angular) {
        s.stop_locked("invalid_command");
        throw std::invalid_argument("velocity not finite or exceeds configured limits");
    }
    if (!s.state.armed) throw std::runtime_error("not armed: " + s.state.reason);
    const auto command = encode({linear,angular});
    if (command != zero) s.reset_stationary();
    if (command == zero || s.target == zero) s.next_tx = {};
    s.target = command;
    s.refreshed = now;
}
}
