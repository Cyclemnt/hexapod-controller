#ifndef HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_
#define HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_

#include "hexapod_hardware/i_serial_port.hpp"

namespace hexapod::hardware {

// Linux POSIX termios serial port (raw 8N1, non-canonical, supports B1000000).
class PosixSerialPort final : public ISerialPort {
public:
    PosixSerialPort() noexcept = default;
    ~PosixSerialPort() override;

    PosixSerialPort(const PosixSerialPort&) = delete;
    PosixSerialPort& operator=(const PosixSerialPort&) = delete;
    PosixSerialPort(PosixSerialPort&& other) noexcept;
    PosixSerialPort& operator=(PosixSerialPort&& other) noexcept;

    [[nodiscard]] bool open(const std::string& device, uint32_t baudrate) override;
    void close() noexcept override;
    [[nodiscard]] bool isOpen() const noexcept override;

    [[nodiscard]] bool writeBytes(std::span<const uint8_t> data) override;
    [[nodiscard]] size_t readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs) override;
    void flush() noexcept override;

private:
    int fd_{-1};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_
