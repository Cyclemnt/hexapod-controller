#include "hexapod_hardware/sts3215_bus.hpp"

#include <algorithm>

namespace hexapod::hardware {
namespace {
constexpr uint8_t kRead = 0x02, kWrite = 0x03, kSyncRead = 0x82, kSyncWrite = 0x83;
constexpr uint8_t kFeedbackLength = 6, kHealthLength = 4;

uint8_t checksum(std::span<const uint8_t> body) {
    unsigned sum = 0;
    for (const uint8_t b : body) sum += b;
    return static_cast<uint8_t>(~sum & 0xFFU);
}

struct Status {
    uint8_t id{0}, error{0};
    std::span<const uint8_t> params{};
    size_t consumed{0};  ///< 0 = no packet found
};

/// Finds the next valid status packet (from expectedId, or from anyone for the broadcast id).
Status decode(std::span<const uint8_t> rx, uint8_t expectedId, size_t maxParams) {
    for (size_t i = 0; i + 5 < rx.size(); ++i) {
        if (rx[i] != 0xFF || rx[i + 1] != 0xFF) continue;
        const uint8_t id = rx[i + 2];
        const size_t length = rx[i + 3];
        const size_t total = 4 + length;
        if (length < 2 || i + total > rx.size() || length - 2 > maxParams) continue;
        if (checksum(rx.subspan(i + 2, total - 3)) != rx[i + total - 1]) continue;
        if (expectedId != sts::kBroadcastId && id != expectedId) continue;
        return {id, rx[i + 4], rx.subspan(i + 5, length - 2), i + total};
    }
    return {};
}

void unpack(std::span<const uint8_t> p, RawFeedback& out) {
    const auto word = [&](int i) { return static_cast<uint16_t>(p[i] | (p[i + 1] << 8)); };
    out.position = word(0);
    out.speed = word(2);
    out.load = word(4);
    out.valid = true;
}
}  // namespace

bool Sts3215Bus::open(const std::string& device, uint32_t baudrate, uint32_t timeoutMs,
                      std::optional<bool> echo) {
    timeoutMs_ = timeoutMs;
    echo_ = echo.value_or(false);  // unset: detected on the first sync read
    fallbackStart_ = 0;
    return port_.isOpen() || port_.open(device, baudrate);
}

size_t Sts3215Bus::encode(uint8_t id, uint8_t instruction, std::span<const uint8_t> params) {
    const size_t total = 6 + params.size();
    tx_[0] = tx_[1] = 0xFF;
    tx_[2] = id;
    tx_[3] = static_cast<uint8_t>(params.size() + 2);
    tx_[4] = instruction;
    std::copy(params.begin(), params.end(), tx_.begin() + 5);
    tx_[total - 1] = checksum({tx_.data() + 2, total - 3});
    return total;
}

bool Sts3215Bus::drainEcho(size_t length) {
    if (!echo_) return true;
    const auto timeout = std::min(timeoutMs_, static_cast<uint32_t>(std::max<size_t>(2, (length + 29) / 30)));
    return port_.readBytes({rx_.data(), length}, timeout) == length &&
           std::equal(tx_.begin(), tx_.begin() + length, rx_.begin());
}

bool Sts3215Bus::send(size_t length) {
    if (!port_.isOpen()) return false;
    port_.flushInput();
    return port_.writeBytes({tx_.data(), length});
}

/// Sends a packet and waits for its status reply. A servo error flag does not make it fail.
bool Sts3215Bus::request(uint8_t id, size_t length, std::span<uint8_t> reply, uint32_t timeoutMs) {
    lastErrorId_ = id;
    lastErrorFlags_ = 0;
    if (!send(length) || !drainEcho(length)) return false;
    const uint32_t timeout = timeoutMs > 0 ? std::min(timeoutMs_, timeoutMs) : timeoutMs_;
    const size_t n = port_.readBytes({rx_.data(), 6 + reply.size()}, timeout);
    const Status status = decode({rx_.data(), n}, id, reply.size());
    if (status.consumed == 0) return false;
    lastErrorId_ = status.id;
    lastErrorFlags_ = status.error;
    if (status.params.size() != reply.size()) return false;
    std::copy(status.params.begin(), status.params.end(), reply.begin());
    return true;
}

bool Sts3215Bus::write(uint8_t id, uint8_t reg, std::initializer_list<uint8_t> data, uint32_t timeoutMs) {
    std::array<uint8_t, 8> params{reg};
    std::copy(data.begin(), data.end(), params.begin() + 1);
    const size_t length = encode(id, kWrite, {params.data(), data.size() + 1});
    if (id == sts::kBroadcastId) {
        lastErrorId_ = lastErrorFlags_ = 0;
        return send(length) && drainEcho(length);
    }
    return request(id, length, {}, timeoutMs) && lastErrorFlags_ == 0;
}

bool Sts3215Bus::syncWriteGoalPositions(std::span<const uint8_t> ids, std::span<const uint16_t> ticks) {
    std::array<uint8_t, 2 + 3 * kMaxServos> params{sts::kRegGoalPosition, 2};
    size_t n = 2;
    for (size_t i = 0; i < ids.size(); ++i) {
        params[n++] = ids[i];
        params[n++] = static_cast<uint8_t>(ticks[i] & 0xFF);
        params[n++] = static_cast<uint8_t>(ticks[i] >> 8);
    }
    const size_t length = encode(sts::kBroadcastId, kSyncWrite, {params.data(), n});
    lastErrorId_ = lastErrorFlags_ = 0;
    return send(length) && drainEcho(length);
}

bool Sts3215Bus::syncRead(std::span<const uint8_t> ids, std::span<RawFeedback> out) {
    const size_t n = ids.size();
    std::fill(out.begin(), out.end(), RawFeedback{});
    uint8_t errorId = 0, errorFlags = 0;
    const auto noteError = [&](size_t i, uint8_t error) {
        if (error == 0) return;
        out[i].errorFlags |= error;
        errorId = ids[i];
        errorFlags = error;
    };

    std::array<uint8_t, 2 + kMaxServos> params{sts::kRegPresentPosition, kFeedbackLength};
    std::copy(ids.begin(), ids.end(), params.begin() + 2);
    const size_t length = encode(sts::kBroadcastId, kSyncRead, {params.data(), n + 2});
    const size_t expected = std::min(n * (6 + kFeedbackLength), rx_.size());

    if (send(length) && drainEcho(length)) {
        size_t received = port_.readBytes({rx_.data(), expected}, timeoutMs_);
        // Echo auto detection: our own request came back first. Drop it and read the rest.
        if (!echo_ && received >= length && std::equal(tx_.begin(), tx_.begin() + length, rx_.begin())) {
            echo_ = true;
            std::copy(rx_.begin() + length, rx_.begin() + received, rx_.begin());
            received -= length;
            if (received < expected) {
                received += port_.readBytes({rx_.data() + received, expected - received}, timeoutMs_);
            }
        }
        for (size_t offset = 0; offset < received;) {
            const Status status = decode({rx_.data() + offset, received - offset}, sts::kBroadcastId,
                                         kFeedbackLength);
            if (status.consumed == 0) break;
            offset += status.consumed;
            const size_t i = std::find(ids.begin(), ids.end(), status.id) - ids.begin();
            if (i == n) continue;
            noteError(i, status.error);
            if (!out[i].valid && status.params.size() == kFeedbackLength) unpack(status.params, out[i]);
        }
    }

    size_t missing = std::count_if(out.begin(), out.end(), [](const auto& f) { return !f.valid; });
    if (missing > 0) {  // Retry one missing servo individually (round robin).
        size_t i = fallbackStart_ % n;
        while (out[i].valid) i = (i + 1) % n;
        fallbackStart_ = (i + 1) % n;
        std::array<uint8_t, kFeedbackLength> reply{};
        const std::array<uint8_t, 2> read{sts::kRegPresentPosition, kFeedbackLength};
        const bool ok = request(ids[i], encode(ids[i], kRead, read), reply, kShortTimeoutMs);
        noteError(i, lastErrorFlags_);
        if (ok) {
            unpack(reply, out[i]);
            --missing;
        }
    }
    lastErrorId_ = errorId;
    lastErrorFlags_ = errorFlags;
    return missing == 0;
}

bool Sts3215Bus::readHealth(uint8_t id, ServoHealth& out) {
    std::array<uint8_t, kHealthLength> reply{};
    const std::array<uint8_t, 2> read{sts::kRegPresentVoltage, kHealthLength};
    if (!request(id, encode(id, kRead, read), reply, kShortTimeoutMs)) return false;
    out = {reply[0] * 0.1, reply[1], static_cast<uint8_t>(reply[3] | lastErrorFlags_), true};
    return true;
}

}  // namespace hexapod::hardware
