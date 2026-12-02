#ifndef DRIVER_CHECK_HPP
#define DRIVER_CHECK_HPP
#include "gpio_backend.hpp"
#include <functional>
#include <string>

// Bench diagnostic ONLY. No motors connected; no encoder-stall requirement.
// Fixed 2-second pulses, fixed 50% duty, manual re-arm for each pulse.
// separate bench state machine for checking the unloaded driver
class DriverCheck {
public:
    typedef std::function<void(const std::string&)> Output;
    DriverCheck(GpioBackend& gpio, Output output);
    void command(const std::string& text);
    void tick(double dt);
    void shutdown();

private:

    // keep gpio and feedback for the bench test
    GpioBackend& gpio_;
    Output out_;
    Feedback feedback_;

    // latches for arm and wheel drop fault
    bool armed_ = false, fault_ = false;
    int mode_ = 0;
    double elapsed_ = 0;
    void refresh();
    void stop(const std::string& reason);
    void status();
};
#endif
