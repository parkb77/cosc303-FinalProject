#include "driver_check.hpp"
#include <sstream>
#include <cmath>

// setup bench test with outputs off
DriverCheck::DriverCheck(GpioBackend& gpio, Output output) : gpio_(gpio), out_(output) {
    gpio_.stop();
    refresh();
}

// stop motion
void DriverCheck::stop(const std::string& reason) {
    gpio_.stop();
    armed_ = false;
    mode_ = 0;
    elapsed_ = 0;
    out_("STOP: " + reason);
}

// check for faults and failures
void DriverCheck::refresh() {
    feedback_ = gpio_.poll();
    if (feedback_.wd_edge || feedback_.wd[0] || feedback_.wd[1]) {
        if (!fault_ || mode_ || armed_) stop("wheel_drop");
        fault_ = true;
        armed_ = false;
    }
}

// output current state
void DriverCheck::status() {
    static const char* names[] = {"IDLE", "ZERO_DUTY", "LEFT", "RIGHT", "BOTH"};
    std::ostringstream s;
    s << "mode=" << names[mode_] << " armed=" << armed_ << " fault=" << (fault_ ? "wheel_drop" : "none")
      << " WD_L=" << feedback_.wd[0] << " WD_R=" << feedback_.wd[1] << " raw_L=" << feedback_.edges[0]
      << " raw_R=" << feedback_.edges[1] << " commanded_STBY=" << (mode_ ? 1 : 0)
      << " commanded_L_IN1=0 L_IN2=" << ((mode_ == 1 || mode_ == 2 || mode_ == 4) ? 1 : 0)
      << " commanded_R_IN1=0 R_IN2=" << ((mode_ == 1 || mode_ == 3 || mode_ == 4) ? 1 : 0)
      << " commanded_duty_L=" << gpio_.duty(0) << " commanded_duty_R=" << gpio_.duty(1);
    out_(s.str());
}

// handle input commands and explicit arm for each test pulse
void DriverCheck::command(const std::string& text) {
    std::istringstream in(text);
    std::string cmd, extra;
    if (!(in >> cmd) || in >> extra) {
        out_("REJECT: use one command per line");
        return;
    }
    if (cmd == "stop") {
        stop("operator");
        return;
    }
    refresh();
    if (cmd == "status") {
        status();
        return;
    }
    if (cmd == "reset") {
        if (mode_) {
            out_("REJECT: pulse_active");
            return;
        }
        if (feedback_.wd[0] || feedback_.wd[1]) {
            out_("REJECT: wheel_drop_active");
            return;
        }
        gpio_.clear_drop();
        fault_ = false;
        armed_ = false;
        out_("RESET: outputs off; explicit arm required");
        return;
    }
    if (cmd == "arm") {
        if (fault_ || mode_) {
            out_("REJECT: fault_or_pulse_active");
            return;
        }
        armed_ = true;
        out_("ARMED: one pulse allowed");
        return;
    }
    int requested = cmd == "zero" ? 1 : cmd == "left" ? 2 : cmd == "right" ? 3 : cmd == "both" ? 4 : 0;
    if (!requested) {
        out_("Commands: status, reset, arm, zero, left, right, both, stop, quit");
        return;
    }
    if (!armed_ || fault_ || mode_) {
        out_("REJECT: reset/arm required or pulse active");
        return;
    }
    mode_ = requested;
    elapsed_ = 0;
    gpio_.drive((mode_ == 1 || mode_ == 2 || mode_ == 4) ? 1 : 0,
                (mode_ == 1 || mode_ == 3 || mode_ == 4) ? 1 : 0, mode_ == 1 ? 0 : .5, mode_ == 1 ? 0 : .5);

    // drive() checks WD again before enabling; propagate a newly latched drop.
    refresh();
    if (mode_) {
        out_("PULSE: at most 2 seconds; commanded levels below are NOT physical measurements");
        status();
    }
}

// handle timing and stop at the pulse limit
void DriverCheck::tick(double dt) {
    refresh();
    if (!mode_) return;
    if (!std::isfinite(dt) || dt < 0 || dt > .25) {
        stop("control_loop_stall");
        return;
    }
    elapsed_ += dt;
    if (elapsed_ >= 2) stop("pulse_finished_rearm_required");
}

// stop all no more inputs allowed
void DriverCheck::shutdown() {
    stop("shutdown");
}
