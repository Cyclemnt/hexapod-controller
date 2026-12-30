#include "hexapod_hardware/posix_serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>

namespace hexapod::hardware {
namespace {
using Clock = std::chrono::steady_clock;

speed_t toSpeed(uint32_t baudrate) {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 500000: return B500000;
        case 576000: return B576000;
        case 921600: return B921600;
        case 1000000: return B1000000;
        default: return B0;
    }
}

/// Waits for `events` until the deadline; false on timeout or error.
bool waitFor(int fd, short events, Clock::time_point deadline) {
    while (true) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        if (Clock::now() >= deadline) return false;
        pollfd pfd{fd, events, 0};
        const int ready = ::poll(&pfd, 1, static_cast<int>(left));
        if (ready < 0 && errno == EINTR) continue;
        return ready > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) == 0 && (pfd.revents & events) != 0;
    }
}
}  // namespace

bool PosixSerialPort::isSupportedBaudrate(uint32_t baudrate) {
    return toSpeed(baudrate) != B0;
}

bool PosixSerialPort::open(const std::string& device, uint32_t baudrate) {
    close();
    const speed_t speed = toSpeed(baudrate);
    if (speed == B0) return false;
    const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;

    termios tty{};
    bool ok = ::tcgetattr(fd, &tty) == 0;
    ::cfmakeraw(&tty);
    tty.c_cflag |= CLOCAL | CREAD | CS8;
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    ok = ok && ::cfsetispeed(&tty, speed) == 0 && ::cfsetospeed(&tty, speed) == 0 &&
         ::tcsetattr(fd, TCSANOW, &tty) == 0;
    if (!ok) {
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}

void PosixSerialPort::close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
}

bool PosixSerialPort::writeBytes(std::span<const uint8_t> data) {
    if (fd_ < 0) return false;
    const auto deadline = Clock::now() + std::chrono::milliseconds(10);
    size_t written = 0;
    while (written < data.size()) {
        if (Clock::now() >= deadline) return false;
        const ssize_t n = ::write(fd_, data.data() + written, data.size() - written);
        if (n > 0) {
            written += static_cast<size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK) || !waitFor(fd_, POLLOUT, deadline)) {
            return false;
        }
    }
    return true;
}

size_t PosixSerialPort::readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs) {
    if (fd_ < 0) return 0;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    size_t total = 0;
    while (total < buffer.size() && waitFor(fd_, POLLIN, deadline)) {
        const ssize_t n = ::read(fd_, buffer.data() + total, buffer.size() - total);
        if (n > 0) {
            total += static_cast<size_t>(n);
        } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            break;
        }
    }
    return total;
}

void PosixSerialPort::flushInput() {
    if (fd_ >= 0) ::tcflush(fd_, TCIFLUSH);
}

}  // namespace hexapod::hardware
