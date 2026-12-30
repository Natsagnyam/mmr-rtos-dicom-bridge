#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace mmr {

static constexpr std::uint8_t kProtoVersion = 0x01U;
static constexpr std::size_t kHeaderSize = 5U;
static constexpr std::size_t kCrcSize = 4U;
static constexpr std::size_t kMaxPayload = 32U;

enum class MsgType : std::uint8_t {
    TargetCmd = 0x01U,
    Telemetry = 0x02U,
    EStop     = 0x7FU,
};

struct Frame {
    std::uint8_t ver{kProtoVersion};
    MsgType type{MsgType::TargetCmd};
    std::uint16_t seq{0U};
    std::uint8_t payload_len{0U};
    std::uint8_t payload[kMaxPayload]{};
};

struct TargetCmd {
    float target_yaw_deg{0.0f};
    float target_depth_mm{0.0f};
    std::uint32_t flags{0U};
};

inline bool clamp_target_cmd(TargetCmd& cmd) noexcept {
    bool clamped = false;
    if (cmd.target_yaw_deg < -180.0f) { cmd.target_yaw_deg = -180.0f; clamped = true; }
    if (cmd.target_yaw_deg >  180.0f) { cmd.target_yaw_deg =  180.0f; clamped = true; }
    if (cmd.target_depth_mm <   0.0f) { cmd.target_depth_mm =   0.0f; clamped = true; }
    if (cmd.target_depth_mm > 150.0f) { cmd.target_depth_mm = 150.0f; clamped = true; }
    return clamped;
}

inline std::uint32_t crc32_ieee(const std::uint8_t* data, std::size_t len) noexcept {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const std::uint32_t mask = -(crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

inline std::size_t encode_frame(const Frame& f, std::uint8_t* out, std::size_t out_cap) noexcept {
    if (f.payload_len > kMaxPayload) return 0U;
    const std::size_t total = kHeaderSize + f.payload_len + kCrcSize;
    if (out_cap < total) return 0U;

    out[0] = f.ver;
    out[1] = static_cast<std::uint8_t>(f.type);
    out[2] = static_cast<std::uint8_t>(f.seq & 0xFFU);
    out[3] = static_cast<std::uint8_t>((f.seq >> 8U) & 0xFFU);
    out[4] = f.payload_len;
    if (f.payload_len > 0U) {
        std::memcpy(&out[kHeaderSize], f.payload, f.payload_len);
    }
    const std::uint32_t crc = crc32_ieee(out, kHeaderSize + f.payload_len);
    const std::size_t off = kHeaderSize + f.payload_len;
    out[off + 0] = static_cast<std::uint8_t>(crc & 0xFFU);
    out[off + 1] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
    out[off + 2] = static_cast<std::uint8_t>((crc >> 16U) & 0xFFU);
    out[off + 3] = static_cast<std::uint8_t>((crc >> 24U) & 0xFFU);
    return total;
}

inline bool decode_frame(const std::uint8_t* buf, std::size_t len, Frame& out) noexcept {
    if (len < kHeaderSize + kCrcSize) return false;
    if (buf[0] != kProtoVersion) return false;
    const std::uint8_t plen = buf[4];
    if (plen > kMaxPayload) return false;
    if (len != kHeaderSize + plen + kCrcSize) return false;

    const std::size_t off = kHeaderSize + plen;
    const std::uint32_t rx_crc =
        static_cast<std::uint32_t>(buf[off + 0]) |
        (static_cast<std::uint32_t>(buf[off + 1]) << 8U) |
        (static_cast<std::uint32_t>(buf[off + 2]) << 16U) |
        (static_cast<std::uint32_t>(buf[off + 3]) << 24U);

    if (crc32_ieee(buf, off) != rx_crc) return false;

    out.ver = buf[0];
    out.type = static_cast<MsgType>(buf[1]);
    out.seq = static_cast<std::uint16_t>(buf[2] | (buf[3] << 8U));
    out.payload_len = plen;
    if (plen > 0U) {
        std::memcpy(out.payload, &buf[kHeaderSize], plen);
    }
    return true;
}

}  // namespace mmr
