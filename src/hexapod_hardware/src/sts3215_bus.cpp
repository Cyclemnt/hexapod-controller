#include "hexapod_hardware/sts3215_bus.hpp"

#include <algorithm>
#include <cstddef>

namespace hexapod::hardware {

Sts3215Bus::Sts3215Bus(PosixSerialPort& serialPort,
                       double maxTorqueNm,
                       uint32_t timeoutMs) noexcept
    : serialPort_(serialPort),
      maxTorqueNm_(maxTorqueNm),
      timeoutMs_(timeoutMs) {}

bool Sts3215Bus::drainEcho(size_t txLength) {
    if (!halfDuplexEcho_ || txLength == 0 || txLength > rxBuffer_.size()) {
        return true;
    }
    const size_t nEcho = serialPort_.readBytes(
        std::span<uint8_t>(rxBuffer_.data(), txLength), timeoutMs_);
    return nEcho == txLength;
}

bool Sts3215Bus::sendAndReceiveStatus(uint8_t id, size_t txLength, size_t expectedParamLen,
                                      std::span<uint8_t> outParams) {
    if (!serialPort_.isOpen() || txLength == 0) {
        return false;
    }

    serialPort_.flush();
    if (!serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLength))) {
        return false;
    }

    if (halfDuplexEcho_ && !drainEcho(txLength)) {
        return false;
    }

    const size_t expectedRxLen = 6 + expectedParamLen;
    if (expectedRxLen > rxBuffer_.size()) {
        return false;
    }

    const size_t nRead = serialPort_.readBytes(
        std::span<uint8_t>(rxBuffer_.data(), expectedRxLen), timeoutMs_);
    if (nRead < 6) {
        return false;
    }

    uint8_t err = 0;
    size_t paramLen = 0;
    const size_t consumed = Sts3215Protocol::decodeStatusPacket(
        std::span<const uint8_t>(rxBuffer_.data(), nRead), id, err, outParams, paramLen);

    return (consumed > 0 && err == 0 && paramLen == expectedParamLen);
}

bool Sts3215Bus::ping(uint8_t id) {
    if (!serialPort_.isOpen()) {
        return false;
    }

    const size_t txLen = Sts3215Protocol::encodePing(id, txBuffer_);
    if (txLen == 0) {
        return false;
    }

    serialPort_.flush();
    if (!serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLen))) {
        return false;
    }

    if (halfDuplexEcho_) {
        if (!drainEcho(txLen)) {
            return false;
        }
        const size_t nRead = serialPort_.readBytes(std::span<uint8_t>(rxBuffer_.data(), 6), timeoutMs_);
        if (nRead < 6) {
            return false;
        }
        uint8_t err = 0;
        size_t paramLen = 0;
        const size_t consumed = Sts3215Protocol::decodeStatusPacket(
            std::span<const uint8_t>(rxBuffer_.data(), nRead), id, err, {}, paramLen);
        return (consumed > 0 && err == 0 && paramLen == 0);
    }

    // Auto-detect half-duplex TX/RX echo (6-byte echo + 6-byte status = 12 bytes)
    const size_t nRead = serialPort_.readBytes(std::span<uint8_t>(rxBuffer_.data(), 12), timeoutMs_);
    if (nRead < 6) {
        return false;
    }

    size_t statusOffset = 0;
    if (nRead >= 12 &&
        std::equal(txBuffer_.begin(),
                   txBuffer_.begin() + static_cast<std::ptrdiff_t>(txLen),
                   rxBuffer_.begin())) {
        halfDuplexEcho_ = true;
        statusOffset = txLen;
    }

    uint8_t err = 0;
    size_t paramLen = 0;
    const size_t consumed = Sts3215Protocol::decodeStatusPacket(
        std::span<const uint8_t>(rxBuffer_.data() + statusOffset, nRead - statusOffset),
        id, err, {}, paramLen);
    return (consumed > 0 && err == 0 && paramLen == 0);
}

bool Sts3215Bus::setTorqueEnable(uint8_t id, bool enable) {
    return writeByte(id, Sts3215Protocol::kRegTorqueEnable, enable ? 1U : 0U);
}

bool Sts3215Bus::configureMotionProfile(uint8_t id, uint8_t accel, uint16_t goalTime, uint16_t goalSpeed) {
    if (!writeByte(id, Sts3215Protocol::kRegAcceleration, accel)) {
        return false;
    }
    if (!writeWord(id, Sts3215Protocol::kRegGoalTime, goalTime)) {
        return false;
    }
    return writeWord(id, Sts3215Protocol::kRegGoalSpeed, goalSpeed);
}

bool Sts3215Bus::writeByte(uint8_t id, uint8_t regAddr, uint8_t value) {
    const size_t txLen = Sts3215Protocol::encodeWriteByte(id, regAddr, value, txBuffer_);
    if (id == Sts3215Protocol::kBroadcastId) {
        if (!serialPort_.isOpen() ||
            !serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLen))) {
            return false;
        }
        (void)drainEcho(txLen);
        return true;
    }
    return sendAndReceiveStatus(id, txLen, 0, {});
}

bool Sts3215Bus::writeWord(uint8_t id, uint8_t regAddr, uint16_t value) {
    const size_t txLen = Sts3215Protocol::encodeWriteWord(id, regAddr, value, txBuffer_);
    if (id == Sts3215Protocol::kBroadcastId) {
        if (!serialPort_.isOpen() ||
            !serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLen))) {
            return false;
        }
        (void)drainEcho(txLen);
        return true;
    }
    return sendAndReceiveStatus(id, txLen, 0, {});
}

bool Sts3215Bus::readBytes(uint8_t id, uint8_t regAddr, uint8_t length, std::span<uint8_t> outData) {
    if (outData.size() < length) {
        return false;
    }
    const size_t txLen = Sts3215Protocol::encodeRead(id, regAddr, length, txBuffer_);
    return sendAndReceiveStatus(id, txLen, length, outData);
}

bool Sts3215Bus::syncWriteGoalPositions(std::span<const uint8_t> servoIds,
                                        std::span<const uint16_t> goalTicks) {
    if (!serialPort_.isOpen()) {
        return false;
    }

    const size_t n = servoIds.size();
    if (n == 0 || n > kMaxServos || goalTicks.size() != n) {
        return false;
    }

    for (size_t i = 0; i < n; ++i) {
        const uint16_t clamped = std::min<uint16_t>(goalTicks[i], static_cast<uint16_t>(Sts3215Protocol::kMaxTicks));
        Sts3215Protocol::packU16LE(clamped, syncWritePayload_[i * 2], syncWritePayload_[i * 2 + 1]);
    }

    const size_t txLen = Sts3215Protocol::encodeSyncWrite(
        Sts3215Protocol::kRegGoalPosition,
        2,
        servoIds,
        std::span<const uint8_t>(syncWritePayload_.data(), n * 2),
        txBuffer_);

    if (txLen == 0) {
        return false;
    }

    if (!serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLen))) {
        return false;
    }
    (void)drainEcho(txLen);
    return true;
}

bool Sts3215Bus::syncWriteJointPositions(std::span<const ServoJointConfig> joints,
                                         std::span<const double> jointPositionsRad) {
    const size_t n = joints.size();
    if (n == 0 || n > kMaxServos || jointPositionsRad.size() != n) {
        return false;
    }

    std::array<uint16_t, kMaxServos> ticksScratch{};
    for (size_t i = 0; i < n; ++i) {
        syncIdScratch_[i] = joints[i].servoId;
        ticksScratch[i] = jointRadToTicks(jointPositionsRad[i], joints[i]);
    }

    return syncWriteGoalPositions(
        std::span<const uint8_t>(syncIdScratch_.data(), n),
        std::span<const uint16_t>(ticksScratch.data(), n));
}

bool Sts3215Bus::syncReadFeedback(std::span<const uint8_t> servoIds,
                                  std::span<ServoFeedback> outFeedback) {
    if (!serialPort_.isOpen()) {
        return false;
    }

    const size_t n = servoIds.size();
    if (n == 0 || n > kMaxServos || outFeedback.size() != n) {
        return false;
    }

    for (size_t i = 0; i < n; ++i) {
        outFeedback[i] = ServoFeedback{};
    }

    // 1. Try hardware SyncRead (0x82) on register 56, length 6
    const size_t txLen = Sts3215Protocol::encodeSyncRead(
        Sts3215Protocol::kRegPresentPosition,
        Sts3215Protocol::kFeedbackBlockLength,
        servoIds,
        txBuffer_);

    if (txLen > 0) {
        serialPort_.flush();
        if (serialPort_.writeBytes(std::span<const uint8_t>(txBuffer_.data(), txLen))) {
            const size_t packetLen = 6 + Sts3215Protocol::kFeedbackBlockLength;
            const size_t expectedTotal = n * packetLen;
            const size_t maxRx = std::min(expectedTotal, rxBuffer_.size());

            size_t nRead = 0;
            if (halfDuplexEcho_) {
                if (drainEcho(txLen)) {
                    nRead = serialPort_.readBytes(std::span<uint8_t>(rxBuffer_.data(), maxRx), timeoutMs_);
                }
            } else {
                nRead = serialPort_.readBytes(std::span<uint8_t>(rxBuffer_.data(), maxRx), timeoutMs_);
                // Auto-detect half-duplex TX/RX echo on first SyncRead frame
                if (nRead >= txLen &&
                    std::equal(txBuffer_.begin(),
                               txBuffer_.begin() + static_cast<std::ptrdiff_t>(txLen),
                               rxBuffer_.begin())) {
                    halfDuplexEcho_ = true;
                    const size_t remainingRx = nRead - txLen;
                    if (remainingRx > 0) {
                        std::copy(rxBuffer_.begin() + static_cast<std::ptrdiff_t>(txLen),
                                  rxBuffer_.begin() + static_cast<std::ptrdiff_t>(nRead),
                                  rxBuffer_.begin());
                    }
                    if (remainingRx < maxRx) {
                        const size_t extra = serialPort_.readBytes(
                            std::span<uint8_t>(rxBuffer_.data() + remainingRx, maxRx - remainingRx),
                            timeoutMs_);
                        nRead = remainingRx + extra;
                    } else {
                        nRead = remainingRx;
                    }
                }
            }

            size_t rxOffset = 0;
            std::array<uint8_t, Sts3215Protocol::kFeedbackBlockLength> params{};
            for (size_t i = 0; i < n && rxOffset < nRead; ++i) {
                uint8_t err = 0;
                size_t paramLen = 0;
                const size_t consumed = Sts3215Protocol::decodeStatusPacket(
                    std::span<const uint8_t>(rxBuffer_.data() + rxOffset, nRead - rxOffset),
                    servoIds[i],
                    err,
                    params,
                    paramLen);
                if (consumed == 0) {
                    break;
                }
                rxOffset += consumed;
                if (err == 0 && paramLen == Sts3215Protocol::kFeedbackBlockLength) {
                    outFeedback[i].rawPositionTicks = Sts3215Protocol::unpackU16LE(params[0], params[1]);
                    outFeedback[i].rawSpeed = Sts3215Protocol::unpackU16LE(params[2], params[3]);
                    outFeedback[i].rawLoad = Sts3215Protocol::unpackU16LE(params[4], params[5]);
                    outFeedback[i].valid = true;
                }
            }
        }
    }

    // 2. Bounded sequential Read (0x02) fallback for servos that did not respond to SyncRead.
    // Caps probes per cycle and aborts on first failed read to prevent stalling the RT loop on bus disconnect.
    bool allValid = true;
    size_t missingCount = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!outFeedback[i].valid) {
            ++missingCount;
        }
    }

    if (missingCount > 0) {
        allValid = false;
        std::array<uint8_t, Sts3215Protocol::kFeedbackBlockLength> seqParams{};
        size_t probesDone = 0;
        for (size_t offset = 0; offset < n && probesDone < kMaxSequentialFallbackPerCycle; ++offset) {
            const size_t i = (fallbackStartIndex_ + offset) % n;
            if (outFeedback[i].valid) {
                continue;
            }
            ++probesDone;
            if (readBytes(servoIds[i], Sts3215Protocol::kRegPresentPosition,
                          Sts3215Protocol::kFeedbackBlockLength, seqParams)) {
                outFeedback[i].rawPositionTicks = Sts3215Protocol::unpackU16LE(seqParams[0], seqParams[1]);
                outFeedback[i].rawSpeed = Sts3215Protocol::unpackU16LE(seqParams[2], seqParams[3]);
                outFeedback[i].rawLoad = Sts3215Protocol::unpackU16LE(seqParams[4], seqParams[5]);
                outFeedback[i].valid = true;
                --missingCount;
            } else {
                // Stop probing immediately on timeout/disconnect so RT loop stays responsive
                break;
            }
        }
        fallbackStartIndex_ = (fallbackStartIndex_ + kMaxSequentialFallbackPerCycle) % n;
        allValid = (missingCount == 0);
    }

    return allValid;
}

bool Sts3215Bus::syncReadJointStates(std::span<const ServoJointConfig> joints,
                                     std::span<JointFeedback> outJointStates) {
    const size_t n = joints.size();
    if (n == 0 || n > kMaxServos || outJointStates.size() != n) {
        return false;
    }

    std::array<ServoFeedback, kMaxServos> rawFeedback{};
    for (size_t i = 0; i < n; ++i) {
        syncIdScratch_[i] = joints[i].servoId;
    }

    const bool allOk = syncReadFeedback(
        std::span<const uint8_t>(syncIdScratch_.data(), n),
        std::span<ServoFeedback>(rawFeedback.data(), n));

    for (size_t i = 0; i < n; ++i) {
        if (rawFeedback[i].valid) {
            outJointStates[i].positionRad = ticksToJointRad(rawFeedback[i].rawPositionTicks, joints[i]);
            outJointStates[i].velocityRadPerSec = rawSpeedToJointRadPerSec(rawFeedback[i].rawSpeed, joints[i]);
            outJointStates[i].effortNm = rawLoadToJointTorqueNm(rawFeedback[i].rawLoad, joints[i]);
            outJointStates[i].valid = true;
        } else {
            outJointStates[i].valid = false;
        }
    }

    return allOk;
}

bool Sts3215Bus::readServoHealth(uint8_t id, ServoHealth& outHealth) {
    outHealth = ServoHealth{};
    std::array<uint8_t, Sts3215Protocol::kHealthBlockLength> params{};
    if (!readBytes(id, Sts3215Protocol::kRegPresentVoltage,
                   Sts3215Protocol::kHealthBlockLength, params)) {
        return false;
    }

    outHealth.voltageVolts = static_cast<double>(params[0]) * 0.1;
    outHealth.temperatureCelsius = params[1];
    outHealth.hardwareErrorFlags = params[3];
    outHealth.valid = true;
    return true;
}

uint16_t Sts3215Bus::jointRadToTicks(double jointRad, const ServoJointConfig& cfg) noexcept {
    const double dir = (cfg.direction >= 0) ? 1.0 : -1.0;
    return Sts3215Protocol::radToTicks(cfg.zeroOffsetRad + dir * jointRad);
}

double Sts3215Bus::ticksToJointRad(uint16_t ticks, const ServoJointConfig& cfg) noexcept {
    const double dir = (cfg.direction >= 0) ? 1.0 : -1.0;
    return dir * (Sts3215Protocol::ticksToRad(ticks) - cfg.zeroOffsetRad);
}

double Sts3215Bus::rawSpeedToJointRadPerSec(uint16_t rawSpeed, const ServoJointConfig& cfg) noexcept {
    const double dir = (cfg.direction >= 0) ? 1.0 : -1.0;
    return dir * Sts3215Protocol::decodeSpeedRadPerSec(rawSpeed);
}

double Sts3215Bus::rawLoadToJointTorqueNm(uint16_t rawLoad, const ServoJointConfig& cfg) noexcept {
    const double dir = (cfg.direction >= 0) ? 1.0 : -1.0;
    return dir * Sts3215Protocol::decodeLoadNm(rawLoad, cfg.maxTorqueNm);
}

}  // namespace hexapod::hardware