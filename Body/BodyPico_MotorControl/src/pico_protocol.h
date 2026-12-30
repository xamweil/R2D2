#pragma once

// Pico -> Jetson return protocol, shared by both firmware projects.
// Wire: AC 5A | type:u8 | payload length:u8 | payload | CRC16:u16 LE
// CRC-16/CCITT-FALSE covers type, length, and payload (not SOF).
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <limits>

namespace pico_protocol {

constexpr uint8_t SOF1 = 0xAC;
constexpr uint8_t SOF2 = 0x5A;
constexpr std::size_t ANGLE_COUNT = 5;
constexpr std::size_t MAX_PAYLOAD_BYTES = 128;
constexpr std::size_t HEADER_BYTES = 4;
constexpr std::size_t CRC_BYTES = 2;
constexpr std::size_t MAX_FRAME_BYTES = HEADER_BYTES + MAX_PAYLOAD_BYTES + CRC_BYTES;
constexpr std::size_t VOTED_ANGLES_BYTES = 2 + 1 + ANGLE_COUNT * 4;
constexpr uint8_t ALL_ANGLES_MASK = (1U << ANGLE_COUNT) - 1U;

enum class Type : uint8_t { VotedAngles = 1, Log = 2 };
enum class Level : uint8_t { Debug = 0, Info = 1, Warn = 2, Error = 3 };
enum class Angle : uint8_t { ShoulderLeft, ShoulderRight, FootLeft, FootRight, Head };

struct Packet {
    Type type{};
    uint8_t length = 0;
    std::array<uint8_t, MAX_PAYLOAD_BYTES> payload{};
};

inline bool valid_length(Type type, std::size_t length) {
    switch (type) {
        case Type::VotedAngles: return length == VOTED_ANGLES_BYTES;
        case Type::Log: return length >= 2 && length <= MAX_PAYLOAD_BYTES;
        default: return false;
    }
}

inline uint16_t crc16(const uint8_t* data, std::size_t length) {
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1) ^ 0x1021U)
                                  : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

inline std::size_t encode(Type type, const uint8_t* payload, std::size_t length,
                          uint8_t* out, std::size_t capacity) {
    if (!valid_length(type, length) || capacity < HEADER_BYTES + length + CRC_BYTES)
        return 0;
    out[0] = SOF1;
    out[1] = SOF2;
    out[2] = static_cast<uint8_t>(type);
    out[3] = static_cast<uint8_t>(length);
    std::memcpy(out + HEADER_BYTES, payload, length);
    const uint16_t crc = crc16(out + 2, 2 + length);
    out[HEADER_BYTES + length] = static_cast<uint8_t>(crc);
    out[HEADER_BYTES + length + 1] = static_cast<uint8_t>(crc >> 8);
    return HEADER_BYTES + length + CRC_BYTES;
}

struct VotedAngles {
    // Sequence increments on each telemetry frame. It is not a clock.
    uint16_t sequence = 0;
    uint8_t valid_mask = 0;
    std::array<float, ANGLE_COUNT> angles{};

    bool is_valid(Angle id) const {
        const auto i = static_cast<std::size_t>(id);
        return i < ANGLE_COUNT && (valid_mask & (1U << i)) != 0;
    }

    // Invalid angles are serialized as 0.0; only valid_mask defines validity.
    bool serialize(uint8_t* out, std::size_t len) const {
        static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                      "Protocol needs IEEE-754 binary32 floats");
        if (len < VOTED_ANGLES_BYTES || (valid_mask & ~ALL_ANGLES_MASK)) return false;
        out[0] = static_cast<uint8_t>(sequence);
        out[1] = static_cast<uint8_t>(sequence >> 8);
        out[2] = valid_mask;
        for (std::size_t i = 0; i < ANGLE_COUNT; ++i) {
            const float value = (valid_mask & (1U << i)) ? angles[i] : 0.0f;
            if (!std::isfinite(value)) return false;
            uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            for (std::size_t b = 0; b < 4; ++b)
                out[3 + i * 4 + b] = static_cast<uint8_t>(bits >> (8 * b));
        }
        return true;
    }

    bool deserialize(const uint8_t* in, std::size_t len) {
        if (len != VOTED_ANGLES_BYTES || (in[2] & ~ALL_ANGLES_MASK)) return false;
        VotedAngles decoded{};
        decoded.sequence = static_cast<uint16_t>(in[0]) |
                           (static_cast<uint16_t>(in[1]) << 8);
        decoded.valid_mask = in[2];
        for (std::size_t i = 0; i < ANGLE_COUNT; ++i) {
            uint32_t bits = 0;
            for (std::size_t b = 0; b < 4; ++b)
                bits |= static_cast<uint32_t>(in[3 + i * 4 + b]) << (8 * b);
            float value = 0.0f;
            std::memcpy(&value, &bits, sizeof(value));
            if (decoded.valid_mask & (1U << i)) {
                if (!std::isfinite(value)) return false;
                decoded.angles[i] = value;
            }
        }
        *this = decoded;
        return true;
    }
};

// Log payload is one Level byte, then 1..127 text bytes (no terminator).
inline std::size_t encode_log(Level level, const char* text, std::size_t length,
                              uint8_t* out, std::size_t capacity) {
    if (length == 0 || length >= MAX_PAYLOAD_BYTES ||
        static_cast<uint8_t>(level) > static_cast<uint8_t>(Level::Error)) return 0;
    std::array<uint8_t, MAX_PAYLOAD_BYTES> payload{};
    payload[0] = static_cast<uint8_t>(level);
    std::memcpy(payload.data() + 1, text, length);
    return encode(Type::Log, payload.data(), length + 1, out, capacity);
}

// Bounded streaming decoder. Retains partial data and resynchronizes after
// junk or a bad CRC by searching the remaining bytes for the next SOF pair.
class Decoder {
public:
    void reset() { _size = 0; }

    template <typename Handler>
    void push(uint8_t byte, Handler&& handle) {
        // Defensive bound; the parse loop below normally makes this impossible.
        if (_size == _buffer.size()) _discard(1);
        _buffer[_size++] = byte;
        while (_size >= 2) {
            if (_buffer[0] != SOF1 || _buffer[1] != SOF2) {
                _discard(1);
                continue;
            }
            if (_size < HEADER_BYTES) return;
            const auto type = static_cast<Type>(_buffer[2]);
            const auto length = _buffer[3];
            if (!valid_length(type, length)) {
                _discard(1);
                continue;
            }
            const std::size_t total = HEADER_BYTES + length + CRC_BYTES;
            if (_size < total) return;
            const uint16_t expected = static_cast<uint16_t>(_buffer[total - 2]) |
                                      (static_cast<uint16_t>(_buffer[total - 1]) << 8);
            if (crc16(_buffer.data() + 2, 2 + length) != expected) {
                _discard(1);
                continue;
            }
            Packet packet{};
            packet.type = type;
            packet.length = length;
            std::memcpy(packet.payload.data(), _buffer.data() + HEADER_BYTES, length);
            _discard(total);
            handle(packet);
        }
        if (_size == 1 && _buffer[0] != SOF1) reset();
    }

private:
    std::array<uint8_t, MAX_FRAME_BYTES> _buffer{};
    std::size_t _size = 0;
    void _discard(std::size_t count) {
        _size -= count;
        if (_size) std::memmove(_buffer.data(), _buffer.data() + count, _size);
    }
};

} // namespace pico_protocol