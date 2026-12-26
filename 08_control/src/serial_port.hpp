#pragma once
#include <c10b/protocol.hpp>
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <system_error>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace c10b::detail {
class Port {
    int fd_ = -1;
    bool exclusive_ = false;

    void check(int result, const char* what) {
        if (result < 0) throw std::system_error(errno, std::generic_category(), what);
    }
public:
    Port() = default;
    Port(const Port&) = delete;
    Port& operator=(const Port&) = delete;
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
        using Clock = std::chrono::steady_clock;
        using namespace std::chrono_literals;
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
}
