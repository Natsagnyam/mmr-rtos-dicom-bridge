#pragma once
#include <cstddef>
#include <cstdint>

namespace mmr {

// Worst-case COBS overhead: 1 byte per 254 bytes + framing overhead
inline constexpr std::size_t cobs_max_encoded_size(std::size_t len) noexcept {
    return len + (len / 254U) + 2U;
}

// Encodes `src[0..len)` into COBS format (no trailing 0x00 delimiter).
// Returns encoded byte count, or 0 on invalid buffer/overflow.
inline std::size_t cobs_encode(const std::uint8_t* src, std::size_t len,
                               std::uint8_t* dst, std::size_t dst_cap) noexcept {
    if (src == nullptr || dst == nullptr) return 0U;
    if (dst_cap < cobs_max_encoded_size(len)) return 0U;

    std::size_t read_idx = 0U;
    std::size_t write_idx = 1U;
    std::size_t code_idx = 0U;
    std::uint8_t code = 1U;

    while (read_idx < len) {
        const std::uint8_t b = src[read_idx];
        if (b == 0U) {
            dst[code_idx] = code;
            code_idx = write_idx++;
            code = 1U;
            ++read_idx;
        } else {
            dst[write_idx++] = b;
            ++code;
            ++read_idx;
            if (code == 0xFFU) {
                dst[code_idx] = code;
                code_idx = write_idx++;
                code = 1U;
            }
        }
    }

    dst[code_idx] = code;
    return write_idx;
}

// Decodes COBS `src[0..len)` (excluding trailing 0x00 delimiter).
// Returns decoded byte count, or 0 on malformed/truncated input.
inline std::size_t cobs_decode(const std::uint8_t* src, std::size_t len,
                               std::uint8_t* dst, std::size_t dst_cap) noexcept {
    if (src == nullptr || dst == nullptr || len == 0U) return 0U;

    std::size_t read_idx = 0U;
    std::size_t write_idx = 0U;

    while (read_idx < len) {
        const std::uint8_t code = src[read_idx++];
        if (code == 0U) return 0U;  // Unexpected zero inside COBS block

        const std::size_t copy_len = static_cast<std::size_t>(code - 1U);
        if (read_idx + copy_len > len) return 0U;  // Truncated block
        if (write_idx + copy_len > dst_cap) return 0U;

        for (std::size_t i = 0U; i < copy_len; ++i) {
            const std::uint8_t b = src[read_idx++];
            if (b == 0U) return 0U;
            dst[write_idx++] = b;
        }

        if (code < 0xFFU && read_idx < len) {
            if (write_idx + 1U > dst_cap) return 0U;
            dst[write_idx++] = 0U;
        }
    }

    return write_idx;
}

}  // namespace mmr
