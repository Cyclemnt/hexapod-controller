#ifndef HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_
#define HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_

#include "hexapod_hardware/i_i2c_bus.hpp"

namespace hexapod::hardware {

// Linux POSIX i2c-dev implementation using ioctl(I2C_SLAVE).
class PosixI2cBus final : public II2cBus {
public:
    PosixI2cBus() noexcept = default;
    ~PosixI2cBus() override;

    PosixI2cBus(const PosixI2cBus&) = delete;
    PosixI2cBus& operator=(const PosixI2cBus&) = delete;
    PosixI2cBus(PosixI2cBus&& other) noexcept;
    PosixI2cBus& operator=(PosixI2cBus&& other) noexcept;

    [[nodiscard]] bool open(const std::string& device, uint8_t slaveAddr) override;
    void close() noexcept override;
    [[nodiscard]] bool isOpen() const noexcept override;

    [[nodiscard]] bool writeRegister(uint8_t reg, uint8_t value) override;
    [[nodiscard]] bool readRegisters(uint8_t startReg, std::span<uint8_t> outData) override;

private:
    int fd_{-1};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_POSIX_I2C_BUS_HPP_
