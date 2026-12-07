#ifndef HEXAPOD_HARDWARE_I_SERIAL_PORT_HPP_
#define HEXAPOD_HARDWARE_I_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace hexapod::hardware {

// Abstract serial port interface enabling unit testing without physical hardware.
class ISerialPort {
public:
    virtual ~ISerialPort() = default;

    [[nodiscard]] virtual bool open(const std::string& device, uint32_t baudrate) = 0;
    virtual void close() noexcept = 0;
    [[nodiscard]] virtual bool isOpen() const noexcept = 0;

    [[nodiscard]] virtual bool writeBytes(std::span<const uint8_t> data) = 0;
    [[nodiscard]] virtual size_t readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs) = 0;
    virtual void flush() noexcept = 0;
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_I_SERIAL_PORT_HPP_
