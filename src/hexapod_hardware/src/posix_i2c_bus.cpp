#include "hexapod_hardware/posix_i2c_bus.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <utility>

namespace hexapod::hardware {

PosixI2cBus::~PosixI2cBus() {
    close();
}

PosixI2cBus::PosixI2cBus(PosixI2cBus&& other) noexcept
    : fd_(std::exchange(other.fd_, -1)) {}

PosixI2cBus& PosixI2cBus::operator=(PosixI2cBus&& other) noexcept {
    if (this != &other) {
        close();
        fd_ = std::exchange(other.fd_, -1);
    }
    return *this;
}

bool PosixI2cBus::open(const std::string& device, uint8_t slaveAddr) {
    close();

    const int fd = ::open(device.c_str(), O_RDWR);
    if (fd < 0) {
        return false;
    }

    if (::ioctl(fd, I2C_SLAVE, slaveAddr) < 0) {
        ::close(fd);
        return false;
    }

    fd_ = fd;
    return true;
}

void PosixI2cBus::close() noexcept {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool PosixI2cBus::isOpen() const noexcept {
    return fd_ >= 0;
}

bool PosixI2cBus::writeRegister(uint8_t reg, uint8_t value) {
    if (fd_ < 0) {
        return false;
    }
    const std::array<uint8_t, 2> buf{reg, value};
    const ssize_t n = ::write(fd_, buf.data(), buf.size());
    return n == static_cast<ssize_t>(buf.size());
}

bool PosixI2cBus::readRegisters(uint8_t startReg, std::span<uint8_t> outData) {
    if (fd_ < 0 || outData.empty()) {
        return false;
    }

    if (::write(fd_, &startReg, 1) != 1) {
        return false;
    }

    size_t totalRead = 0;
    while (totalRead < outData.size()) {
        const ssize_t n = ::read(fd_, outData.data() + totalRead, outData.size() - totalRead);
        if (n > 0) {
            totalRead += static_cast<size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }
    return true;
}

}  // namespace hexapod::hardware
