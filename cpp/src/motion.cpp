#include "motion.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>

namespace {

// Pi for turning calculations
const double PI = 3.14159265358979323846;

// needed to support
bool integer(const std::string& s, std::int64_t& n) {
    if (s.empty()) return false;
    std::istringstream in(s);
    in.imbue(std::locale::classic());
    char extra;
    return bool(in >> n) && !(in >> extra);
}

// keep direction between -pi and pi.
double wrap(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}
}

// function load config. reads in variables needed for distance and timing calculations
Config Config::load(const std::string& path) {
    Config c;
    std::ifstream f(path.c_str());
    if (!f) throw std::runtime_error("cannot_open_config");

    // map to store the vars with their values
    std::map<std::string, double*> fields = {{"grid_m", &c.grid_m},
                                             {"circumference_m", &c.circumference_m},
                                             {"track_m", &c.track_m},
                                             {"left_cpr", &c.left_cpr},
                                             {"right_cpr", &c.right_cpr},
                                             {"ticks_per_second", &c.ticks_per_second},
                                             {"timeout_s", &c.timeout_s},
                                             {"stall_s", &c.stall_s},
                                             {"mismatch_fraction", &c.mismatch_fraction},
                                             {"hardware_seconds_per_m", &c.hardware_seconds_per_m},
                                             {"left_duty", &c.left_duty},
                                             {"right_duty", &c.right_duty},
                                             {"max_duty", &c.max_duty},
                                             {"sync_gain_per_m", &c.sync_gain_per_m},
                                             {"sync_max_trim", &c.sync_max_trim},
                                             {"ramp_s", &c.ramp_s},
                                             {"ccw_turn_scale", &c.ccw_turn_scale}};

    // handle already parsed vars
    std::map<std::string, bool> seen;
    std::string line;

    // config file parsing from tutorial found online
    while (std::getline(f, line)) {
        line = line.substr(0, line.find('#'));
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        std::replace(line.begin(), line.end(), '=', ' ');
        std::istringstream in(line);
        std::string key, extra;
        double value;
        if (!(in >> key >> value) || in >> extra || !fields.count(key) || seen[key] ||
            !std::isfinite(value) || value <= 0 || value > 1e6)
            throw std::runtime_error("invalid_config");
        *fields[key] = value;
        seen[key] = true;
    }
    if (c.mismatch_fraction >= 1) throw std::runtime_error("invalid_mismatch_fraction");
    if (c.max_duty > .65 || c.left_duty > c.max_duty || c.right_duty > c.max_duty || c.sync_max_trim > .25 ||
        c.sync_gain_per_m > 20 || c.ramp_s < .1 || c.ramp_s > 1)
        throw std::runtime_error("invalid_pwm_config");
    if (c.ccw_turn_scale < .8 || c.ccw_turn_scale > 1.25) throw std::runtime_error("invalid_ccw_turn_scale");
    return c;
}

// motion constructor
Motion::Motion(const Config& c, Output output, GpioBackend* hardware) : c_(c), out_(output), hw_(hardware) {
    odometry_track_m_ = c_.track_m;
    if (hw_) refresh_hardware();
}

// read the actual encoders and WD switches when hardware is connected
void Motion::refresh_hardware() {
    if (!hw_) return;
    Feedback f = hw_->poll();
    edge_total_[0] = f.edges[0];
    edge_total_[1] = f.edges[1];
    wd_[0] = f.wd[0];
    wd_[1] = f.wd[1];
    if (f.wd_edge || wd_[0] || wd_[1]) fail("wheel_drop");
}

// function emit allows the roomba to report on status including command status, state, wheel states, and faults
void Motion::emit(std::int64_t id, const std::string& status, const std::string& error) {

    // All strings serialized here are fixed internal tokens, not raw user input.
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s << std::setprecision(12);

    // outuput the filled in json
    s << "{\"id\":" << id << ",\"status\":\"" << status << "\",\"backend\":\"" << (hw_ ? "gpio" : "mock")
      << "\","
      << "\"state\":\"" << state_ << "\",\"active_id\":" << active_id_ << ",\"fault\":\"" << fault_
      << "\",\"error\":\"" << error << "\","
      << "\"left_count\":" << count_[0] << ",\"right_count\":" << count_[1]
      << ",\"left_target\":" << target_[0] << ",\"right_target\":" << target_[1]
      << ",\"left_wd\":" << (wd_[0] ? "true" : "false") << ",\"right_wd\":" << (wd_[1] ? "true" : "false")
      << ",\"armed\":" << (armed_ ? "true" : "false") << ",\"left_raw_edges\":" << edge_total_[0]
      << ",\"right_raw_edges\":" << edge_total_[1]
      << ",\"encoders_verified\":" << ((hw_ && hw_->encoders()) ? "true" : "false")
      << ",\"motion_enabled\":" << ((!hw_ || hw_->enabled()) ? "true" : "false")
      << ",\"pwm_hz\":" << (hw_ && hw_->enabled() ? 20000 : 0)
      << ",\"left_duty\":" << (hw_ ? hw_->duty(0) : 0) << ",\"right_duty\":" << (hw_ ? hw_->duty(1) : 0)
      << ",\"ccw_turn_scale\":" << c_.ccw_turn_scale << ",\"odometry_track_m\":" << odometry_track_m_
      << ",\"movement_timeout_s\":" << deadline_s_ << ",\"pose_source\":\""
      << (hw_ ? (hw_->encoders() ? "encoder_odometry" : "unavailable") : "mock_odometry")
      << "\",\"pose\":{\"x_m\":" << x_ << ",\"y_m\":" << y_ << ",\"heading_rad\":" << heading_ << "}}";
    out_(s.str());
}

// targets are relative to where this command starts and counts keep adding up
bool Motion::remaining(int i) const {
    return std::llabs(count_[i] - start_[i]) < std::llabs(target_[i]);
}

// fault stays latched until CLEAR_FAULT, STOP does not clear it
void Motion::fail(const std::string& fault) {
    if (hw_) hw_->stop();
    armed_ = false;
    std::int64_t id = active_id_;
    active_id_ = 0;
    state_ = "FAULT";
    fault_ = fault;
    fractional_[0] = fractional_[1] = 0;
    if (id) emit(id, "failed", fault);
}

// check last state and failure condition
void Motion::begin(std::int64_t id, double left, double right, double effective_track) {
    if (state_ == "FAULT") {
        emit(id, "rejected", "fault_latched");
        return;
    }
    if (active_id_) {
        emit(id, "rejected", "busy");
        return;
    }
    if (wd_[0] || wd_[1]) {
        fail("wheel_drop");
        emit(id, "rejected", "wheel_drop");
        return;
    }
    if (hw_ && !hw_->enabled()) {
        emit(id, "rejected", "hardware_motion_disabled");
        return;
    }
    if (hw_ && !armed_) {
        emit(id, "rejected", "not_armed");
        return;
    }

    // meters -> counts, rounded to a whole encoder edge
    double a = left * c_.left_cpr / c_.circumference_m;
    double b = right * c_.right_cpr / c_.circumference_m;
    if (!std::isfinite(a) || !std::isfinite(b) || std::abs(a) > 1e12 || std::abs(b) > 1e12) {
        emit(id, "rejected", "target_out_of_range");
        return;
    }
    target_[0] = std::llround(a);
    target_[1] = std::llround(b);
    odometry_track_m_ = effective_track;
    for (int i = 0; i < 2; ++i) {
        start_[i] = count_[i];
        quiet_[i] = 0;
        fractional_[i] = 0;
    }
    deadline_s_ =
        c_.timeout_s + (hw_ ? std::max(std::abs(left), std::abs(right)) * c_.hardware_seconds_per_m : 0);
    if (hw_) {
        Feedback f = hw_->poll();
        raw_[0] = f.edges[0];
        raw_[1] = f.edges[1];
        wd_[0] = f.wd[0];
        wd_[1] = f.wd[1];
        if (f.wd_edge || wd_[0] || wd_[1]) {
            fail("wheel_drop");
            emit(id, "rejected", "wheel_drop");
            return;
        }
    }

    // update state and emit move status
    elapsed_ = 0;
    active_id_ = id;
    state_ = "MOVING";
    emit(id, "accepted");
    if (hw_) drive_hardware();
    if (!remaining(0) && !remaining(1)) {
        active_id_ = 0;
        state_ = "IDLE";
        emit(id, "completed");
    }
}

// set speed from the config and slow the wheel that gets ahead
void Motion::drive_hardware() {
    if (!hw_) return;
    double duty[2] = {c_.left_duty, c_.right_duty};

    // Compare normalized completion, expressed as equivalent metres. Slow ONLY
    // the leading wheel; never increase a wheel beyond its configured base.
    if (remaining(0) && remaining(1) && target_[0] && target_[1]) {
        double p0 = double(std::llabs(count_[0] - start_[0])) / std::llabs(target_[0]);
        double p1 = double(std::llabs(count_[1] - start_[1])) / std::llabs(target_[1]);
        double length = .5 * (std::llabs(target_[0]) * c_.circumference_m / c_.left_cpr +
                              std::llabs(target_[1]) * c_.circumference_m / c_.right_cpr);
        double trim = std::min(c_.sync_max_trim, std::abs(p0 - p1) * length * c_.sync_gain_per_m);
        int lead = p0 > p1 ? 0 : 1;
        duty[lead] = std::max(0.0, duty[lead] - trim);
    }
    const double ramp = std::min(1.0, elapsed_ / c_.ramp_s);
    hw_->drive(remaining(0) ? (target_[0] < 0 ? -1 : 1) : 0, remaining(1) ? (target_[1] < 0 ? -1 : 1) : 0,
               std::min(c_.max_duty, duty[0]) * ramp, std::min(c_.max_duty, duty[1]) * ramp);
}

// function command() parses and calculates command and handles sequential request ids
// command line example: 12 MOVE 2  (request id, command, arguments).
void Motion::command(const std::string& line) {

    // holding vars for input parsing
    std::istringstream in(line);
    std::vector<std::string> a;
    std::string word;
    while (in >> word)
        a.push_back(word);
    std::int64_t id;

    // check validity of id
    if (a.empty() || !integer(a[0], id) || id <= 0) {
        emit(0, "rejected", "invalid_id");
        return;
    }

    // check sequential
    if (id <= last_id_) {
        emit(id, "rejected", "id_not_increasing");
        return;
    }
    last_id_ = id;

    // check command
    if (a.size() < 2) {
        emit(id, "rejected", "missing_command");
        return;
    }
    const std::string& cmd = a[1];
    std::int64_t n;

    // STOP removes drive before any sensor read or response serialization.
    if (cmd == "STOP" && a.size() == 2 && hw_) hw_->stop();
    refresh_hardware();

    // handle move command
    if (cmd == "MOVE") {
        if (a.size() != 3 || !integer(a[2], n) || n < -20 || n > 20) {
            emit(id, "rejected", "invalid_move");
            return;
        }
        begin(id, n * c_.grid_m, n * c_.grid_m, c_.track_m);

        // handle turn command
    } else if (cmd == "TURN") {
        if (a.size() != 4 || (a[2] != "CW" && a[2] != "CCW") || !integer(a[3], n) || n < 1 || n > 4) {
            emit(id, "rejected", "invalid_turn");
            return;
        }

        // A directional effective track models the measured CCW under-turn.
        // Apply the same model to the encoder-based heading estimate; the pose
        // remains an estimate, not an independent measurement of physical yaw.
        double track = c_.track_m * (a[2] == "CCW" ? c_.ccw_turn_scale : 1.0);

        // inplace turn one wheel goes forward the other goes back
        double d = track * PI * n / 4.0;
        begin(id, a[2] == "CW" ? d : -d, a[2] == "CW" ? -d : d, track);

        // handle stop and check/set fault and idle disarm
    } else if (cmd == "STOP" && a.size() == 2) {
        armed_ = false;
        std::int64_t old = active_id_;
        active_id_ = 0;
        if (state_ != "FAULT") state_ = "IDLE";
        fractional_[0] = fractional_[1] = 0;
        if (old) emit(old, "cancelled", "stopped");
        emit(id, "completed"); // STOP never clears a latched fault.

                               // output current state
    } else if (cmd == "GET_STATE" && a.size() == 2) {
        emit(id, "completed");

        // clear the fault latch set vars to correct state after fault
    } else if (cmd == "CLEAR_FAULT" && a.size() == 2) {
        if (active_id_)
            emit(id, "rejected", "busy");
        else if (wd_[0] || wd_[1])
            emit(id, "rejected", "wheel_drop_active");
        else {
            if (hw_) hw_->clear_drop();
            armed_ = false;
            state_ = "IDLE";
            fault_.clear();
            emit(id, "completed");
        }

        // ARM latch allows gui to confirm allowance of commands
    } else if (cmd == "ARM" && a.size() == 2) {
        if (state_ == "FAULT")
            emit(id, "rejected", "fault_latched");
        else if (active_id_)
            emit(id, "rejected", "busy");
        else if (hw_ && !hw_->enabled())
            emit(id, "rejected", "hardware_motion_disabled");
        else {
            armed_ = true;
            emit(id, "completed");
        }

        // reset sets x,y and current heading to 0
    } else if (cmd == "RESET_POSE" && a.size() == 2) {
        if (active_id_)
            emit(id, "rejected", "busy");
        else if (state_ == "FAULT")
            emit(id, "rejected", "fault_latched");
        else {
            x_ = y_ = heading_ = 0;
            armed_ = false;
            emit(id, "completed");
        }

        // fault injections let us exercise the state machine without any wires.
    } else if (cmd == "MOCK" && a.size() == 5 && (a[3] == "L" || a[3] == "R")) {
        if (hw_) {
            emit(id, "rejected", "mock_only");
            return;
        }
        int i = a[3] == "L" ? 0 : 1;
        if (a[2] == "WD" && (a[4] == "0" || a[4] == "1")) {
            wd_[i] = a[4] == "1";
            if (wd_[i]) fail("wheel_drop");
            emit(id, "completed");
        } else if (a[2] == "STALL" && (a[4] == "0" || a[4] == "1")) {
            stalled_[i] = a[4] == "1";
            emit(id, "completed");
        } else if (a[2] == "RATE" && integer(a[4], n) && n >= 1 && n <= 200) {
            rate_[i] = n / 100.0;
            emit(id, "completed");
        } else
            emit(id, "rejected", "invalid_mock");
    } else
        emit(id, "rejected", "invalid_command");
}

// called by the main loop even if python hasnt sent another command
void Motion::tick(double dt) {

    // check for faults and failures
    Feedback feedback;
    if (hw_) {
        feedback = hw_->poll();
        wd_[0] = feedback.wd[0];
        wd_[1] = feedback.wd[1];
        edge_total_[0] = feedback.edges[0];
        edge_total_[1] = feedback.edges[1];
        if (feedback.wd_edge || wd_[0] || wd_[1]) {
            fail("wheel_drop");
            return;
        }
    }
    if (!active_id_ || dt <= 0) return;
    if (wd_[0] || wd_[1]) {
        fail("wheel_drop");
        return;
    }
    elapsed_ += dt;
    if (hw_ && dt > .25) {
        fail("control_loop_stall");
        return;
    }
    if (elapsed_ >= deadline_s_) {
        fail("movement_timeout");
        return;
    }
    double travel[2] = {0, 0};
    bool no_progress = false;
    for (int i = 0; i < 2; ++i) {
        if (!remaining(i)) continue;
        std::int64_t steps;
        if (hw_) {
            steps = feedback.edges[i] - raw_[i];
            raw_[i] = feedback.edges[i];
        } else {

            // sim encoder edges build up, only need leftover
            if (!stalled_[i]) fractional_[i] += c_.ticks_per_second * rate_[i] * dt;
            steps = static_cast<std::int64_t>(fractional_[i]);
            fractional_[i] -= steps;
            steps = std::min<long long>(steps, std::llabs(target_[i]) - std::llabs(count_[i] - start_[i]));
        }
        int sign = target_[i] < 0 ? -1 : 1;
        count_[i] += sign * steps;
        travel[i] = sign * steps * c_.circumference_m / (i == 0 ? c_.left_cpr : c_.right_cpr);
        quiet_[i] = steps ? 0 : quiet_[i] + dt;
        if (remaining(i) && quiet_[i] >= c_.stall_s) no_progress = true;
    }

    // differential-drive odometry: average distance and difference in wheel travel
    // logic sourced from two wheel odometry tutorial, adapted to roomba and config
    double ds = (travel[0] + travel[1]) / 2.0;
    double da = (travel[1] - travel[0]) / odometry_track_m_;
    double scale = std::abs(da) < 1e-12 ? 1.0 : std::sin(da / 2) / (da / 2);
    x_ += ds * scale * std::cos(heading_ + da / 2);
    y_ += ds * scale * std::sin(heading_ + da / 2);
    heading_ = wrap(heading_ + da);

    // check for progress
    if (no_progress) {
        fail("encoder_no_progress");
        return;
    }

    // calculate progress
    double progress[2];
    for (int i = 0; i < 2; ++i)
        progress[i] =
            target_[i] == 0 ? 1.0 : double(std::llabs(count_[i] - start_[i])) / std::llabs(target_[i]);

    // make sure both wheels move appropriately
    if (elapsed_ > .3 && std::abs(progress[0] - progress[1]) > c_.mismatch_fraction) {
        fail("wheel_mismatch");
        return;
    }

    // finish move with no remaining set idle and complete
    if (!remaining(0) && !remaining(1)) {
        if (hw_) hw_->stop();
        std::int64_t old = active_id_;
        active_id_ = 0;
        state_ = "IDLE";
        emit(old, "completed");
    } else if (hw_)
        drive_hardware();
}

// stop all no more inputs allowed
void Motion::shutdown() {
    if (hw_) hw_->stop();
    armed_ = false;
    std::int64_t old = active_id_;
    active_id_ = 0;
    state_ = "IDLE";
    if (old) emit(old, "cancelled", "input_closed");
}
