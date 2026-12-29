#include "hexapod_hardware/posix_i2c_bus.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <limits>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <utility>

namespace hexapod::hardware {

PosixI2cBus::~PosixI2cBus() {
    close();
}

PosixI2cBus::PosixI2cBus(PosixI2cBus&& other) noexcept
    : fd_(std::exchange(other.fd_, -1)),
      slaveAddr_(std::exchange(other.slaveAddr_, 0)) {}

PosixI2cBus& PosixI2cBus::operator=(PosixI2cBus&& other) noexcept {
    if (this != &other) {
        close();
        fd_ = std::exchange(other.fd_, -1);
        slaveAddr_ = std::exchange(other.slaveAddr_, 0);
    }
    return *this;
}

bool PosixI2cBus::open(const std::string& device, uint8_t slaveAddr) {
    close();

    const int fd = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }

    if (::ioctl(fd, I2C_SLAVE, slaveAddr) < 0) {
        ::close(fd);
        return false;
    }

    fd_ = fd;
    slaveAddr_ = slaveAddr;
    return true;
}

void PosixI2cBus::close() noexcept {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    slaveAddr_ = 0;
}

bool PosixI2cBus::isOpen() const noexcept {
    return fd_ >= 0;
}

bool PosixI2cBus::writeRegister(uint8_t reg, uint8_t value) {
    if (fd_ < 0) {
        return false;
    }
    const std::array<uint8_t, 2> buf{reg, value};
    size_t totalWritten = 0;
    while (totalWritten < buf.size()) {
        const ssize_t n = ::write(fd_, buf.data() + totalWritten, buf.size() - totalWritten);
        if (n > 0) {
            totalWritten += static_cast<size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }
    return true;
}

bool PosixI2cBus::readRegisters(uint8_t startReg, std::span<uint8_t> outData) {
    if (fd_ < 0 || outData.empty() ||
        outData.size() > std::numeric_limits<uint16_t>::max()) {
        return false;
    }

    std::array<struct i2c_msg, 2> msgs{};
    msgs[0].addr = slaveAddr_;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = &startReg;

    msgs[1].addr = slaveAddr_;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = static_cast<uint16_t>(outData.size());
    msgs[1].buf = outData.data();

    struct i2c_rdwr_ioctl_data rdwr{};
    rdwr.msgs = msgs.data();
    rdwr.nmsgs = static_cast<uint32_t>(msgs.size());

    int ret = -1;
    do {
        ret = ::ioctl(fd_, I2C_RDWR, &rdwr);
    } while (ret < 0 && errno == EINTR);

    return ret == static_cast<int>(msgs.size());
}

}  // namespace hexapod::hardware
