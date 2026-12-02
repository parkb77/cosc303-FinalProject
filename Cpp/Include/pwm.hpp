#ifndef PWM_HPP
#define PWM_HPP
#include <string>

// Injection boundary: production uses kernel hardware PWM, tests use a recorder.
// interface lets tests record duty without touching real pins
class PwmOutput {
public:
    virtual ~PwmOutput() {}

    virtual void set(double left, double right) = 0; // duty fractions [0,1]
};

// kernel pwm control for the actual driver
class SysfsPwm : public PwmOutput {
public:
    explicit SysfsPwm(const std::string& chip = "",
                      const std::string& lock_path = "/run/lock/roomba-motion-pwm.lock");
    ~SysfsPwm();
    SysfsPwm(const SysfsPwm&) = delete;
    SysfsPwm& operator=(const SysfsPwm&) = delete;

    // Call only AFTER GpioBackend has claimed STBY and set it LOW.
    void initialize();
    void set(double left, double right) override;

    const std::string& chip() const {
        return chip_;
    }

    static const unsigned period_ns = 50000; // 20 kHz, identical on both channels
private:

    // store chip path and lock info for cleanup
    std::string chip_;
    int lock_fd_ = -1;
    bool ready_ = false, touched_[2] = {false, false};
    double last_[2] = {-1, -1};
    void cleanup() noexcept;
};
#endif
