#pragma once
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstdint>
#include <cstring>
#include <string>
#include "cobs_codec.hpp"
#include "frame_codec.hpp"

namespace mmr {

struct TelemetrySample {
    float actual_yaw_deg{0.0f};
    float actual_depth_mm{0.0f};
    std::uint32_t fault_mask{0U};
    std::uint32_t tick_ms{0U};
    std::uint16_t seq{0U};
};

class SerialTelemetryReader {
public:
    ~SerialTelemetryReader() { close_port(); }

    bool open_port(const std::string& path) {
        close_port();
        fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) return false;

        termios tio{};
        if (::tcgetattr(fd_, &tio) != 0) {
            close_port();
            return false;
        }
        ::cfmakeraw(&tio);
        ::cfsetispeed(&tio, B115200);
        ::cfsetospeed(&tio, B115200);
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
            close_port();
            return false;
        }
        return true;
    }

    void close_port() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        wire_len_ = 0U;
    }

    bool poll_latest(TelemetrySample& out) {
        if (fd_ < 0) return false;
        bool updated = false;
        std::uint8_t tmp[128];

        for (;;) {
            const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
            if (n <= 0) break;

            for (ssize_t i = 0; i < n; ++i) {
                const std::uint8_t b = tmp[i];
                if (b == 0x00U) {
                    if (wire_len_ > 0U) {
                        std::uint8_t raw[kHeaderSize + kMaxPayload + kCrcSize]{};
                        const std::size_t raw_len =
                            cobs_decode(wire_, wire_len_, raw, sizeof(raw));
                        Frame f{};
                        if (raw_len == (5U + sizeof(TelemetrySample) - 2U) &&
                            decode_frame(raw, raw_len, f) &&
                            f.type == MsgType::Telemetry &&
                            f.payload_len == 16U) {
                            TelemetrySample s{};
                            std::memcpy(&s.actual_yaw_deg, f.payload + 0, 4);
                            std::memcpy(&s.actual_depth_mm, f.payload + 4, 4);
                            std::memcpy(&s.fault_mask, f.payload + 8, 4);
                            std::memcpy(&s.tick_ms, f.payload + 12, 4);
                            s.seq = f.seq;
                            out = s;
                            updated = true;
                        }
                        wire_len_ = 0U;
                    }
                } else if (wire_len_ < sizeof(wire_)) {
                    wire_[wire_len_++] = b;
                } else {
                    wire_len_ = 0U;
                }
            }
        }
        return updated;
    }

private:
    int fd_{-1};
    std::uint8_t wire_[128]{};
    std::size_t wire_len_{0U};
};

}  // namespace mmr
