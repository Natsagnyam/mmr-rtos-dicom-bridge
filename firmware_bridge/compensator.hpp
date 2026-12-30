#pragma once
#include <cstdint>

namespace mmr {

struct LeadLagState {
    double x_prev{0.0};
    double y_prev{0.0};
};

// Discrete bilinear (Tustin) lead-lag compensator:
// H(z) = K * (b0 + b1*z^-1) / (1 + a1*z^-1)
struct LeadLagCoeffs {
    double gain{1.0};
    double b0{1.0};
    double b1{0.0};
    double a1{0.0};
};

inline double step_lead_lag(const LeadLagCoeffs& c, LeadLagState& s, double input) noexcept {
    const double y = c.gain * (c.b0 * input + c.b1 * s.x_prev) - c.a1 * s.y_prev;
    s.x_prev = input;
    s.y_prev = y;
    return y;
}

template <std::uint32_t Pow2Capacity>
class StaticRing {
    static_assert((Pow2Capacity & (Pow2Capacity - 1U)) == 0U, "Capacity must be power of 2");
    static constexpr std::uint32_t MASK = Pow2Capacity - 1U;

public:
    bool push(std::uint32_t sample) noexcept {
        const std::uint32_t next = (head_ + 1U) & MASK;
        if (next == tail_) {
            return false;
        }
        buf_[head_] = sample;
        head_ = next;
        return true;
    }

    bool pop(std::uint32_t& out) noexcept {
        if (tail_ == head_) {
            return false;
        }
        out = buf_[tail_];
        tail_ = (tail_ + 1U) & MASK;
        return true;
    }

private:
    alignas(64) std::uint32_t head_{0};
    alignas(64) std::uint32_t tail_{0};
    alignas(64) std::uint32_t buf_[Pow2Capacity]{};
};

}  // namespace mmr
