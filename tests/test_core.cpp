#include <gtest/gtest.h>
#include <cstring>
#include "compensator.hpp"
#include "frame_codec.hpp"

TEST(CompensatorTest, LeadLagStepMatchesDifferenceEquation) {
    mmr::LeadLagCoeffs c{1.0, 1.05, -0.95, -0.90};
    mmr::LeadLagState s{};

    const double y0 = mmr::step_lead_lag(c, s, 10.0);
    EXPECT_NEAR(y0, 10.5, 1e-9);

    const double y1 = mmr::step_lead_lag(c, s, 10.0);
    // y1 = 1.0*(1.05*10 + (-0.95)*10) - (-0.90)*10.5 = 1.0 + 9.45 = 10.45
    EXPECT_NEAR(y1, 10.45, 1e-9);
}

TEST(StaticRingTest, PushPopAndFullReject) {
    mmr::StaticRing<4> ring;
    EXPECT_TRUE(ring.push(11U));
    EXPECT_TRUE(ring.push(22U));
    EXPECT_TRUE(ring.push(33U));
    EXPECT_FALSE(ring.push(44U));  // 1 slot reserved to distinguish full vs empty

    std::uint32_t out = 0U;
    EXPECT_TRUE(ring.pop(out));
    EXPECT_EQ(out, 11U);
    EXPECT_TRUE(ring.push(44U));
}

TEST(FrameCodecTest, RoundTripTargetCmd) {
    mmr::TargetCmd cmd{45.0f, 32.5f, 0x03U};
    mmr::Frame tx{};
    tx.type = mmr::MsgType::TargetCmd;
    tx.seq = 42U;
    tx.payload_len = sizeof(cmd);
    std::memcpy(tx.payload, &cmd, sizeof(cmd));

    std::uint8_t wire[64]{};
    const std::size_t n = mmr::encode_frame(tx, wire, sizeof(wire));
    ASSERT_GT(n, 0U);

    mmr::Frame rx{};
    ASSERT_TRUE(mmr::decode_frame(wire, n, rx));
    EXPECT_EQ(rx.seq, 42U);
    EXPECT_EQ(rx.type, mmr::MsgType::TargetCmd);
    EXPECT_EQ(rx.payload_len, sizeof(cmd));
}

TEST(FrameCodecTest, RejectsCorruptedCrc) {
    mmr::Frame tx{};
    tx.type = mmr::MsgType::EStop;
    tx.seq = 7U;
    tx.payload_len = 0U;

    std::uint8_t wire[32]{};
    const std::size_t n = mmr::encode_frame(tx, wire, sizeof(wire));
    ASSERT_GT(n, 0U);

    wire[2] ^= 0x01U;  // Flip 1 bit in sequence byte
    mmr::Frame rx{};
    EXPECT_FALSE(mmr::decode_frame(wire, n, rx));
}

TEST(FrameCodecTest, ClampsOutOfBoundsTarget) {
    mmr::TargetCmd cmd{250.0f, -10.0f, 1U};
    EXPECT_TRUE(mmr::clamp_target_cmd(cmd));
    EXPECT_FLOAT_EQ(cmd.target_yaw_deg, 180.0f);
    EXPECT_FLOAT_EQ(cmd.target_depth_mm, 0.0f);
}
