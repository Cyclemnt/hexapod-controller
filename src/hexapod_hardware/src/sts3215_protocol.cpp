#include "hexapod_hardware/sts3215_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace hexapod::hardware {

uint8_t Sts3215Protocol::computeChecksum(std::span<const uint8_t> body) noexcept {
    uint32_t sum = 0;
    for (const uint8_t b : body) {
        sum += b;
    }
    return static_cast<uint8_t>((~sum) & 0xFFU);
}

size_t Sts3215Protocol::encodePacket(uint8_t id, uint8_t instruction,
                                     std::span<const uint8_t> params,
                                     std::span<uint8_t> outBuffer) noexcept {
    const size_t totalLen = 6 + params.size();
    if (outBuffer.size() < totalLen || params.size() > 250) {
        return 0;
    }

    const uint8_t lengthField = static_cast<uint8_t>(params.size() + 2);
    outBuffer[0] = kHeader0;
    outBuffer[1] = kHeader1;
    outBuffer[2] = id;
    outBuffer[3] = lengthField;
    outBuffer[4] = instruction;

    if (!params.empty()) {
        std::copy(params.begin(), params.end(), outBuffer.begin() + 5);
    }

    outBuffer[totalLen - 1] = computeChecksum(outBuffer.subspan(2, totalLen - 3));
    return totalLen;
}

size_t Sts3215Protocol::encodePing(uint8_t id, std::span<uint8_t> outBuffer) noexcept {
    return encodePacket(id, kInstPing, {}, outBuffer);
}

size_t Sts3215Protocol::encodeRead(uint8_t id, uint8_t regAddr, uint8_t readLength,
                                   std::span<uint8_t> outBuffer) noexcept {
    const uint8_t params[2]{regAddr, readLength};
    return encodePacket(id, kInstRead, params, outBuffer);
}

size_t Sts3215Protocol::encodeWriteByte(uint8_t id, uint8_t regAddr, uint8_t value,
                                        std::span<uint8_t> outBuffer) noexcept {
    const uint8_t params[2]{regAddr, value};
    return encodePacket(id, kInstWrite, params, outBuffer);
}

size_t Sts3215Protocol::encodeWriteWord(uint8_t id, uint8_t regAddr, uint16_t value,
                                        std::span<uint8_t> outBuffer) noexcept {
    uint8_t lo = 0;
    uint8_t hi = 0;
    packU16LE(value, lo, hi);
    const uint8_t params[3]{regAddr, lo, hi};
    return encodePacket(id, kInstWrite, params, outBuffer);
}

size_t Sts3215Protocol::encodeSyncWrite(uint8_t regAddr, uint8_t dataLengthPerServo,
                                        std::span<const uint8_t> servoIds,
                                        std::span<const uint8_t> payload,
                                        std::span<uint8_t> outBuffer) noexcept {
    const size_t n = servoIds.size();
    if (n == 0 || dataLengthPerServo == 0 || payload.size() != n * dataLengthPerServo) {
        return 0;
    }

    // Params: [regAddr, dataLengthPerServo, id_0, data_0..., id_1, data_1..., ...]
    const size_t paramLen = 2 + n * (1 + static_cast<size_t>(dataLengthPerServo));
    const size_t totalLen = 6 + paramLen;
    if (outBuffer.size() < totalLen || paramLen > 250) {
        return 0;
    }

    outBuffer[0] = kHeader0;
    outBuffer[1] = kHeader1;
    outBuffer[2] = kBroadcastId;
    outBuffer[3] = static_cast<uint8_t>(paramLen + 2);
    outBuffer[4] = kInstSyncWrite;
    outBuffer[5] = regAddr;
    outBuffer[6] = dataLengthPerServo;

    size_t offset = 7;
    for (size_t i = 0; i < n; ++i) {
        outBuffer[offset++] = servoIds[i];
        const size_t pStart = i * dataLengthPerServo;
        for (size_t b = 0; b < dataLengthPerServo; ++b) {
            outBuffer[offset++] = payload[pStart + b];
        }
    }

    outBuffer[totalLen - 1] = computeChecksum(outBuffer.subspan(2, totalLen - 3));
    return totalLen;
}

size_t Sts3215Protocol::encodeSyncRead(uint8_t regAddr, uint8_t readLengthPerServo,
                                       std::span<const uint8_t> servoIds,
                                       std::span<uint8_t> outBuffer) noexcept {
    const size_t n = servoIds.size();
    if (n == 0 || readLengthPerServo == 0) {
        return 0;
    }

    const size_t paramLen = 2 + n;
    const size_t totalLen = 6 + paramLen;
    if (outBuffer.size() < totalLen || paramLen > 250) {
        return 0;
    }

    outBuffer[0] = kHeader0;
    outBuffer[1] = kHeader1;
    outBuffer[2] = kBroadcastId;
    outBuffer[3] = static_cast<uint8_t>(paramLen + 2);
    outBuffer[4] = kInstSyncRead;
    outBuffer[5] = regAddr;
    outBuffer[6] = readLengthPerServo;
    std::copy(servoIds.begin(), servoIds.end(), outBuffer.begin() + 7);

    outBuffer[totalLen - 1] = computeChecksum(outBuffer.subspan(2, totalLen - 3));
    return totalLen;
}

size_t Sts3215Protocol::decodeStatusPacket(std::span<const uint8_t> rxBuffer,
                                           uint8_t expectedId,
                                           uint8_t& outId,
                                           uint8_t& outError,
                                           std::span<uint8_t> outParams,
                                           size_t& outParamLen) noexcept {
    outId = 0;
    outError = 0;
    outParamLen = 0;

    if (rxBuffer.size() < 6) {
        return 0;
    }

    for (size_t i = 0; i + 5 < rxBuffer.size(); ++i) {
        if (rxBuffer[i] != kHeader0 || rxBuffer[i + 1] != kHeader1) {
            continue;
        }

        const uint8_t id = rxBuffer[i + 2];
        const uint8_t length = rxBuffer[i + 3];
        if (length < 2) {
            continue;
        }

        const size_t totalLen = 4 + static_cast<size_t>(length);
        if (i + totalLen > rxBuffer.size()) {
            continue;
        }

        const uint8_t expectedCrc = computeChecksum(rxBuffer.subspan(i + 2, totalLen - 3));
        const uint8_t actualCrc = rxBuffer[i + totalLen - 1];
        if (expectedCrc != actualCrc) {
            continue;
        }

        if (expectedId != kBroadcastId && id != expectedId) {
            continue;
        }

        const size_t paramCount = static_cast<size_t>(length) - 2;
        if (paramCount > outParams.size()) {
            continue;
        }

        for (size_t p = 0; p < paramCount; ++p) {
            outParams[p] = rxBuffer[i + 5 + p];
        }
        outId = id;
        outError = rxBuffer[i + 4];
        outParamLen = paramCount;
        return i + totalLen;
    }

    return 0;
}

double Sts3215Protocol::ticksToRad(uint16_t ticks) noexcept {
    constexpr double kRadPerTick = (2.0 * std::numbers::pi) / static_cast<double>(kTicksPerRevolution);
    return (static_cast<double>(ticks) - static_cast<double>(kZeroTicks)) * kRadPerTick;
}

uint16_t Sts3215Protocol::radToTicks(double rad) noexcept {
    constexpr double kTicksPerRad = static_cast<double>(kTicksPerRevolution) / (2.0 * std::numbers::pi);
    const long ticks = std::lround(static_cast<double>(kZeroTicks) + rad * kTicksPerRad);
    const long clamped = std::clamp<long>(ticks, 0L, static_cast<long>(kMaxTicks));
    return static_cast<uint16_t>(clamped);
}

double Sts3215Protocol::decodeSpeedRadPerSec(uint16_t rawSpeed) noexcept {
    const bool negative = (rawSpeed & 0x8000U) != 0U;
    const uint16_t magnitudeTicksPerSec = static_cast<uint16_t>(rawSpeed & 0x7FFFU);
    constexpr double kRadPerTick = (2.0 * std::numbers::pi) / static_cast<double>(kTicksPerRevolution);
    const double speed = static_cast<double>(magnitudeTicksPerSec) * kRadPerTick;
    return negative ? -speed : speed;
}

double Sts3215Protocol::decodeLoadNm(uint16_t rawLoad, double maxTorqueNm) noexcept {
    const bool negative = (rawLoad & 0x0400U) != 0U;  // Bit 10 = sign
    const uint16_t magnitude = std::min<uint16_t>(static_cast<uint16_t>(rawLoad & 0x03FFU), 1000U);
    const double torque = (static_cast<double>(magnitude) / 1000.0) * maxTorqueNm;
    return negative ? -torque : torque;
}

}  // namespace hexapod::hardware
