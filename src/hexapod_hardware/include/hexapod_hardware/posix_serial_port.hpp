#pragma once
#include <cstdint>
#include <span>
#include <string>

namespace hexapod::hardware {

/// Raw 8N1 non blocking serial port.
class PosixSerialPort {
public:
    PosixSerialPort() = default;
    ~PosixSerialPort() { close(); }
    PosixSerialPort(const PosixSerialPort&) = delete;
    PosixSerialPort& operator=(const PosixSerialPort&) = delete;

    static bool isSupportedBaudrate(uint32_t baudrate);
    bool open(const std::string& device, uint32_t baudrate);
    void close();
    bool isOpen() const { return fd_ >= 0; }
    bool writeBytes(std::span<const uint8_t> data);  ///< Gives up after 10 ms
    size_t readBytes(std::span<uint8_t> buffer, uint32_t timeoutMs);
    void flushInput();

private:
    int fd_{-1};
};

}  // namespace hexapod::hardware
