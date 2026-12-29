#ifndef HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_
#define HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_

#include <cstdint>
#include <span>
#include <string>

namespace hexapod::hardware {

// Linux POSIX i2c-dev implementation using ioctl(I2C_SLAVE).
class PosixI2cBus {
public:
    PosixI2cBus() noexcept = default;
    ~PosixI2cBus();

    PosixI2cBus(const PosixI2cBus&) = delete;
    PosixI2cBus& operator=(const PosixI2cBus&) = delete;
    PosixI2cBus(PosixI2cBus&& other) noexcept;
    PosixI2cBus& operator=(PosixI2cBus&& other) noexcept;

    [[nodiscard]] bool open(const std::string& device, uint8_t slaveAddr);
    void close() noexcept;
    [[nodiscard]] bool isOpen() const noexcept;

    [[nodiscard]] bool writeRegister(uint8_t reg, uint8_t value);
    [[nodiscard]] bool readRegisters(uint8_t startReg, std::span<uint8_t> outData);

private:
    int fd_{-1};
    uint8_t slaveAddr_{0};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_
