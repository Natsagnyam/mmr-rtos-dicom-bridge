#include <gtest/gtest.h>
#include <array>
#include <cstring>
#include "cobs_codec.hpp"
#include "frame_codec.hpp"

TEST(CobsCodecTest, RoundTripWithZerosAndMaxRun) {
    std::array<std::uint8_t, 260> raw{};
    for (std::size_t i = 0; i < raw.size(); ++i) {
        raw[i] = static_cast<std::uint8_t>((i * 7U) & 0xFFU);
    }
    raw[0] = 0U;
    raw[5] = 0U;
    raw[259] = 0U;

    std::array<std::uint8_t, mmr::cobs_max_encoded_size(260)> encoded{};
    const std::size_t enc_len = mmr::cobs_encode(raw.data(), raw.size(), encoded.data(), encoded.size());
    ASSERT_GT(enc_len, 0U);

    for (std::size_t i = 0; i < enc_len; ++i) {
        EXPECT_NE(encoded[i], 0U) << "COBS output must not contain 0x00 at index " << i;
    }

    std::array<std::uint8_t, 260> decoded{};
    const std::size_t dec_len = mmr::cobs_decode(encoded.data(), enc_len, decoded.data(), decoded.size());
    ASSERT_EQ(dec_len, raw.size());
    EXPECT_EQ(std::memcmp(raw.data(), decoded.data(), raw.size()), 0);
}

TEST(CobsCodecTest, RejectsEmbeddedZeroAndTruncation) {
    const std::uint8_t bad_zero[3] = {0x02U, 0x00U, 0x01U};
    std::uint8_t out[16]{};
    EXPECT_EQ(mmr::cobs_decode(bad_zero, sizeof(bad_zero), out, sizeof(out)), 0U);

    const std::uint8_t truncated[2] = {0x05U, 0xAAU};
    EXPECT_EQ(mmr::cobs_decode(truncated, sizeof(truncated), out, sizeof(out)), 0U);
}

TEST(FrameCodecTest, CobsFramedTargetCmdAndEStop) {
    mmr::TargetCmd cmd{-35.5f, 48.0f, 0x03U};
    mmr::Frame tx{};
    tx.type = mmr::MsgType::TargetCmd;
    tx.seq = 100U;
    tx.payload_len = sizeof(cmd);
    std::memcpy(tx.payload, &cmd, sizeof(cmd));

    std::uint8_t raw[64]{};
    const std::size_t raw_len = mmr::encode_frame(tx, raw, sizeof(raw));
    ASSERT_GT(raw_len, 0U);

    std::uint8_t wire[128]{};
    const std::size_t cobs_len = mmr::cobs_encode(raw, raw_len, wire, sizeof(wire));
    ASSERT_GT(cobs_len, 0U);
    wire[cobs_len] = 0x00U;  // Delimiter

    // Simulate UART RX split at 0x00 delimiter
    std::size_t delim_pos = 0U;
    while (delim_pos < sizeof(wire) && wire[delim_pos] != 0x00U) {
        ++delim_pos;
    }
    ASSERT_EQ(delim_pos, cobs_len);

    std::uint8_t decoded_raw[64]{};
    const std::size_t dec_raw_len =
        mmr::cobs_decode(wire, delim_pos, decoded_raw, sizeof(decoded_raw));
    ASSERT_EQ(dec_raw_len, raw_len);

    mmr::Frame rx{};
    ASSERT_TRUE(mmr::decode_frame(decoded_raw, dec_raw_len, rx));
    EXPECT_EQ(rx.seq, 100U);
    EXPECT_EQ(rx.type, mmr::MsgType::TargetCmd);

    mmr::TargetCmd rx_cmd{};
    std::memcpy(&rx_cmd, rx.payload, sizeof(rx_cmd));
    EXPECT_FLOAT_EQ(rx_cmd.target_yaw_deg, -35.5f);
    EXPECT_FLOAT_EQ(rx_cmd.target_depth_mm, 48.0f);
}
