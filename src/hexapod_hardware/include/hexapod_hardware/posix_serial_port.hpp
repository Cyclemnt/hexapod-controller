#ifndef HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_
#define HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace hexapod::hardware {

// Linux POSIX termios serial port (raw 8N1, non-canonical, supports B1000000).
class PosixSerialPort {
public:
    PosixSerialPort() noexcept = default;
    ~PosixSerialPort();

    PosixSerialPort(const PosixSerialPort&) = delete;
    PosixSerialPort& operator=(const PosixSerialPort&) = delete;
    PosixSerialPort(PosixSerialPort&& other) noexcept;
    PosixSerialPort& operator=(PosixSerialPort&& other) noexcept;

    [[nodiscard]] bool open(const std::string& device, uint32_t baudrate);
    void close() noexcept;
    [[nodiscard]] bool isOpen() const noexcept;

    [[nodiscard]] bool writeBytes(std::span<const uint8_t> data);
    [[nodiscard]] size_t readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs);
    void flush() noexcept;

    [[nodiscard]] static bool isSupportedBaudrate(uint32_t baudrate) noexcept;

private:
    int fd_{-1};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_POSIX_SERIAL_PORT_HPP_
