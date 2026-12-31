#pragma once
#include <QElapsedTimer>
#include <QString>
#include <cstdint>
#include "serial_telemetry.hpp"

namespace mmr {

struct TelemetryBridgeState {
    bool serial_enabled{false};
    bool link_connected{false};
    bool link_stale{false};
    std::uint64_t frames_rx{0U};
    std::uint32_t last_fault_mask{0U};
    std::uint16_t last_seq{0U};
    float actual_yaw_deg{0.0f};
    float actual_depth_mm{0.0f};
    qint64 age_ms{-1};
};

class TelemetryBridge {
public:
    static constexpr qint64 kStaleTimeoutMs = 250;

    bool attach(const QString& dev_path) {
        device_path_ = dev_path;
        serial_enabled_ = reader_.open_port(dev_path.toStdString());
        connected_ = serial_enabled_;
        age_timer_.invalidate();
        return serial_enabled_;
    }

    TelemetryBridgeState poll() {
        TelemetryBridgeState st{};
        st.serial_enabled = serial_enabled_;
        st.frames_rx = frames_rx_;
        st.last_fault_mask = last_state_.last_fault_mask;
        st.last_seq = last_state_.last_seq;
        st.actual_yaw_deg = last_state_.actual_yaw_deg;
        st.actual_depth_mm = last_state_.actual_depth_mm;

        if (!serial_enabled_) {
            st.link_connected = false;
            st.link_stale = false;
            st.age_ms = -1;
            return st;
        }

        TelemetrySample sample{};
        if (reader_.poll_latest(sample)) {
            ++frames_rx_;
            connected_ = true;
            age_timer_.restart();
            last_state_.last_fault_mask = sample.fault_mask;
            last_state_.last_seq = sample.seq;
            last_state_.actual_yaw_deg = sample.actual_yaw_deg;
            last_state_.actual_depth_mm = sample.actual_depth_mm;
        }

        st.frames_rx = frames_rx_;
        st.last_fault_mask = last_state_.last_fault_mask;
        st.last_seq = last_state_.last_seq;
        st.actual_yaw_deg = last_state_.actual_yaw_deg;
        st.actual_depth_mm = last_state_.actual_depth_mm;
        st.link_connected = connected_;

        if (!age_timer_.isValid()) {
            st.link_stale = true;
            st.age_ms = -1;
        } else {
            st.age_ms = age_timer_.elapsed();
            st.link_stale = (st.age_ms > kStaleTimeoutMs);
        }
        return st;
    }

    static QString format_status(const TelemetryBridgeState& st, const QString& dev_path) {
        if (!st.serial_enabled) {
            return QStringLiteral("MODE: SIM (no serial port)");
        }
        const QString link_tag = st.link_stale
            ? QStringLiteral("LINK STALE / WATCHDOG")
            : QStringLiteral("LINK OK");
        const QString age_tag = (st.age_ms < 0)
            ? QStringLiteral("no-rx")
            : QStringLiteral("%1ms").arg(st.age_ms);
        return QStringLiteral("HIL %1 | %2 (%3) | seq=%4 | rx=%5 | fault=0x%6")
            .arg(dev_path, link_tag, age_tag)
            .arg(st.last_seq)
            .arg(st.frames_rx)
            .arg(st.last_fault_mask, 8, 16, QLatin1Char('0'));
    }

private:
    QString device_path_;
    SerialTelemetryReader reader_;
    bool serial_enabled_{false};
    bool connected_{false};
    std::uint64_t frames_rx_{0U};
    QElapsedTimer age_timer_;
    TelemetryBridgeState last_state_{};
};

}  // namespace mmr
