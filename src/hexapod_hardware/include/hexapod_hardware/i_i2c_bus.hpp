#ifndef HEXAPOD_HARDWARE_I_I2C_BUS_HPP_
#define HEXAPOD_HARDWARE_I_I2C_BUS_HPP_

#include <cstdint>
#include <span>
#include <string>

namespace hexapod::hardware {

// Abstract I2C bus interface enabling unit testing without physical hardware.
class II2cBus {
public:
    virtual ~II2cBus() = default;

    [[nodiscard]] virtual bool open(const std::string& device, uint8_t slaveAddr) = 0;
    virtual void close() noexcept = 0;
    [[nodiscard]] virtual bool isOpen() const noexcept = 0;

    [[nodiscard]] virtual bool writeRegister(uint8_t reg, uint8_t value) = 0;
    [[nodiscard]] virtual bool readRegisters(uint8_t startReg, std::span<uint8_t> outData) = 0;
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_I_I2C_BUS_HPP_
