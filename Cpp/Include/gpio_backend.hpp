#ifndef GPIO_BACKEND_HPP
#define GPIO_BACKEND_HPP
#include <cstdint>
#include <string>
#include "pwm.hpp"

// Physical GPIO only: no simulated encoder increments in this class.
// actual feedback from the wheel encoders and WD switches
struct Feedback {
    std::int64_t edges[2] = {0, 0}; // rising edges, unsigned direction
    bool wd[2] = {false, false};
    bool wd_edge = false; // any WD transition conservatively latches a drop
};

// gpio handles pin requests, input events, and safe output changes
class GpioBackend {
public:
    GpioBackend(const std::string& chip, bool encoders_verified, bool motors_enabled,
                PwmOutput* pwm = nullptr);
    ~GpioBackend();
    GpioBackend(const GpioBackend&) = delete;
    GpioBackend& operator=(const GpioBackend&) = delete;
    Feedback poll();
    void drive(int left, int right, double left_duty = .40,
               double right_duty = .45); // logical -1 reverse, 0 inactive, +1 forward
    void stop();

    void clear_drop() {
        wd_trip_ = false;
    }

    bool enabled() const {
        return motors_enabled_;
    }

    bool encoders() const {
        return encoders_verified_;
    }

    unsigned encoder_pin(bool right) const;

    double duty(int i) const {
        return duty_[i];
    }

private:

    // keep the pwm interface and current output state
    PwmOutput* pwm_;
    double duty_[2] = {0, 0};
    int fd_ = -1;
    bool motors_enabled_ = false;
    bool encoders_verified_ = false;
    bool wd_trip_ = false;

    // Validate each encoder's own event stream, not a counter shared with WD.
    std::uint32_t encoder_seq_[2] = {0, 0};
    std::uint64_t written_ = 0;

    // wheel edge counts keep adding up
    std::int64_t edges_[2] = {0, 0};
    void write(std::uint64_t bits);
};
#endif
