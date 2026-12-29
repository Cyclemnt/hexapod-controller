#include "hexapod_hardware/posix_serial_port.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <limits>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace hexapod::hardware {

namespace {

speed_t toPosixBaudrate(uint32_t baudrate) noexcept {
    switch (baudrate) {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
        case 460800:
            return B460800;
        case 500000:
            return B500000;
        case 576000:
            return B576000;
        case 921600:
            return B921600;
        case 1000000:
            return B1000000;
        default:
            return B0;
    }
}

}  // namespace

PosixSerialPort::~PosixSerialPort() {
    close();
}

PosixSerialPort::PosixSerialPort(PosixSerialPort&& other) noexcept
    : fd_(std::exchange(other.fd_, -1)) {}

PosixSerialPort& PosixSerialPort::operator=(PosixSerialPort&& other) noexcept {
    if (this != &other) {
        close();
        fd_ = std::exchange(other.fd_, -1);
    }
    return *this;
}

bool PosixSerialPort::isSupportedBaudrate(uint32_t baudrate) noexcept {
    return toPosixBaudrate(baudrate) != B0;
}

bool PosixSerialPort::open(const std::string& device, uint32_t baudrate) {
    close();

    const speed_t speed = toPosixBaudrate(baudrate);
    if (speed == B0) {
        return false;
    }

    const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }

    struct termios tty{};
    if (::tcgetattr(fd, &tty) != 0) {
        ::close(fd);
        return false;
    }

    ::cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
        ::close(fd);
        return false;
    }

    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
        ::close(fd);
        return false;
    }

    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}

void PosixSerialPort::close() noexcept {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool PosixSerialPort::isOpen() const noexcept {
    return fd_ >= 0;
}

bool PosixSerialPort::writeBytes(std::span<const uint8_t> data) {
    if (fd_ < 0 || data.empty()) {
        return fd_ >= 0 && data.empty();
    }

    constexpr auto kWriteTimeout = std::chrono::milliseconds(10);
    const auto deadline = std::chrono::steady_clock::now() + kWriteTimeout;

    size_t totalWritten = 0;
    while (totalWritten < data.size()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        const ssize_t n = ::write(fd_, data.data() + totalWritten, data.size() - totalWritten);
        if (n > 0) {
            totalWritten += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return false;
            }
            const auto remainingMs = std::clamp<int64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count(),
                0,
                std::numeric_limits<int>::max());
            struct pollfd pfd{fd_, POLLOUT, 0};
            const int pr = ::poll(&pfd, 1, static_cast<int>(remainingMs));
            if (pr < 0 && errno == EINTR) {
                continue;
            }
            if (pr > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) == 0 &&
                (pfd.revents & POLLOUT) != 0) {
                continue;
            }
        }
        return false;
    }
    return true;
}

size_t PosixSerialPort::readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs) {
    if (fd_ < 0 || buffer.empty()) {
        return 0;
    }

    size_t totalRead = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);

    while (totalRead < buffer.size()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            break;
        }
        const auto remainingMs = std::clamp<int64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count(),
            0,
            std::numeric_limits<int>::max());

        struct pollfd pfd{fd_, POLLIN, 0};
        const int ready = ::poll(&pfd, 1, static_cast<int>(remainingMs));
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (ready == 0) {
            break;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            break;
        }
        if ((pfd.revents & POLLIN) == 0) {
            break;
        }

        const ssize_t n = ::read(fd_, buffer.data() + totalRead, buffer.size() - totalRead);
        if (n > 0) {
            totalRead += static_cast<size_t>(n);
        } else if (n == 0) {
            break;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            break;
        }
    }

    return totalRead;
}

void PosixSerialPort::flush() noexcept {
    if (fd_ >= 0) {
        // Flush RX only so any pending outbound TX bytes (e.g. end of SyncWrite) are not truncated.
        ::tcflush(fd_, TCIFLUSH);
    }
}

}  // namespace hexapod::hardware
