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
bool integer(const std::string& text, std::int64_t& value) {
    if (text.empty()) return false;
    std::istringstream in(text);
    in.imbue(std::locale::classic());
    char extra;
    return bool(in >> value) && !(in >> extra);
}

// keep direction between -pi and pi.
double wrap(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}
}


// function load config. reads in variables needed for distance and timing calculations
Config Config::load(const std::string& path) {
    Config c;
    std::ifstream file(path.c_str());
    if (!file) throw std::runtime_error("cannot_open_config");
    
    // map to store the vars with their values
    std::map<std::string, double*> fields = {
        {"grid_m", &c.grid_m}, {"circumference_m", &c.circumference_m},
        {"track_m", &c.track_m}, {"left_cpr", &c.left_cpr},
        {"right_cpr", &c.right_cpr}, {"ticks_per_second", &c.ticks_per_second},
        {"timeout_s", &c.timeout_s}, {"stall_s", &c.stall_s},
        {"mismatch_fraction", &c.mismatch_fraction}
    };


    // handle already parsed vars
    std::map<std::string, bool> seen;
    std::string line;
    // config file parsing from tutorial found online 
    while (std::getline(file, line)) {
        line = line.substr(0, line.find('#'));  // ignore comments
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        std::replace(line.begin(), line.end(), '=', ' ');

        std::istringstream in(line);
        std::string key, extra;
        double value;
        if (!(in >> key >> value) || in >> extra || !fields.count(key) || seen[key]
            || !std::isfinite(value) || value <= 0 || value > 1e6)
            throw std::runtime_error("invalid_config");

        *fields[key] = value;
        seen[key] = true;
    }
    // error fix/throw
    if (c.mismatch_fraction >= 1)
        throw std::runtime_error("invalid_mismatch_fraction");
    return c;
}

// motion constructor
Motion::Motion(const Config& c, Output output): c_(c), out_(output) {}

// function emit allows the roomba to report on status including command status, state, wheel states, and faults
void Motion::emit(std::int64_t id, const std::string& status, const std::string& error) {
    // only our fixed messages go into these JSON strings.
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s << std::setprecision(12);
    // outuput the filled in json
    s << "{\"id\":" << id << ",\"status\":\"" << status << "\",\"backend\":\"mock\","
      << "\"state\":\"" << state_ << "\",\"active_id\":" << active_id_
      << ",\"fault\":\"" << fault_ << "\",\"error\":\"" << error << "\","
      << "\"left_count\":" << count_[0] << ",\"right_count\":" << count_[1]
      << ",\"left_target\":" << target_[0] << ",\"right_target\":" << target_[1]
      << ",\"left_wd\":" << (wd_[0] ? "true" : "false")
      << ",\"right_wd\":" << (wd_[1] ? "true" : "false")
      << ",\"armed\":" << (armed_ ? "true" : "false")
      << ",\"movement_timeout_s\":" << deadline_s_
      << ",\"pose_source\":\"mock_odometry\",\"pose\":{\"x_m\":" << x_
      << ",\"y_m\":" << y_ << ",\"heading_rad\":" << heading_ << "}}";

    out_(s.str());
}


// targets are relative to where this command starts and counts keep adding up
bool Motion::remaining(int i) const {
    return std::llabs(count_[i] - start_[i]) < std::llabs(target_[i]);
}

// fault stays latched until CLEAR_FAULT, STOP does not clear it
void Motion::fail(const std::string& fault) {
    armed_ = false;
    std::int64_t old = active_id_;
    active_id_ = 0;
    state_ = "FAULT";
    fault_ = fault;
    fractional_[0] = fractional_[1] = 0;

    if (old) emit(old, "failed", fault);
}


void Motion::begin(std::int64_t id, double left, double right) {
    // check last state and failure condition
    if (state_ == "FAULT") { emit(id, "rejected", "fault_latched"); return; }
    if (active_id_) { emit(id, "rejected", "busy"); return; }
    if (wd_[0] || wd_[1]) {
        fail("wheel_drop");
        emit(id, "rejected", "wheel_drop");
        return;
    }

    // meters -> counts, rounded to a whole encoder edge
    double a = left * c_.left_cpr / c_.circumference_m;
    double b = right * c_.right_cpr / c_.circumference_m;
    if (!std::isfinite(a) || !std::isfinite(b) || std::abs(a)>1e12 || std::abs(b)>1e12) {
        emit(id, "rejected", "target_out_of_range");
        return;
    }

    target_[0] = std::llround(a);
    target_[1] = std::llround(b);
    for (int i=0; i<2; ++i) {
        start_[i] = count_[i];
        quiet_[i] = 0;
        fractional_[i] = 0;
    }
    // update state and emit move status
    deadline_s_ = c_.timeout_s;
    elapsed_ = 0;
    active_id_ = id;
    state_ = "MOVING";
    emit(id, "accepted");
    // set back to idle and complete after move
    if (!remaining(0) && !remaining(1)) {  // MOVE 0 finishes right away
        active_id_ = 0;
        state_ = "IDLE";
        emit(id, "completed");
    }
}

// function command() parses and calculates command and handles sequential request ids
// command line example: 12 MOVE 2  (request id, command, arguments).
void Motion::command(const std::string& line) {
    // holding vars for input parsing
    std::istringstream in(line);
    std::vector<std::string> args;
    std::string word;
    while (in >> word) args.push_back(word);
    // check validity of id
    std::int64_t id, n;
    if (args.empty() || !integer(args[0], id) || id<=0) {
        emit(0, "rejected", "invalid_id");
        return;
    }
    // check sequential
    if (id <= last_id_) { emit(id, "rejected", "id_not_increasing"); return; }
    last_id_ = id;
    // check command
    if (args.size()<2) { emit(id, "rejected", "missing_command"); return; }

    const std::string& cmd = args[1];
    // handle move command
    if (cmd == "MOVE") {
        if (args.size()!=3 || !integer(args[2], n) || n < -20 || n>20) {
            emit(id, "rejected", "invalid_move");
            return;
        }
        begin(id, n*c_.grid_m, n*c_.grid_m);
    // handle turn command
    } else if (cmd == "TURN") {
        if (args.size()!=4 || (args[2]!="CW" && args[2]!="CCW")
            || !integer(args[3], n) || n<1 || n>4) {
            emit(id, "rejected", "invalid_turn");
            return;
        }
        // inplace turn one wheel goes forward the other goes back
        double d = c_.track_m * PI * n / 4.0;
        begin(id, args[2]=="CW" ? d : -d, args[2]=="CW" ? -d : d);
    // handle stop and check/set fault and idle disarm
    } else if (cmd == "STOP" && args.size()==2) {
        armed_ = false;
        std::int64_t old = active_id_;
        active_id_ = 0;
        if (state_ != "FAULT") state_ = "IDLE";
        fractional_[0] = fractional_[1] = 0;
        if (old) emit(old, "cancelled", "stopped");
        emit(id, "completed");
    // output current state 
    } else if (cmd == "GET_STATE" && args.size()==2) {
        emit(id, "completed");
    // clear the fault latch set vars to correct state after fault
    } else if (cmd == "CLEAR_FAULT" && args.size()==2) {
        if (active_id_) emit(id, "rejected", "busy");
        else if (wd_[0] || wd_[1]) emit(id, "rejected", "wheel_drop_active");
        else {
            armed_ = false;
            state_ = "IDLE";
            fault_.clear();
            emit(id, "completed");
        }
    // ARM latch allows gui to confirm allowance of commands
    } else if (cmd == "ARM" && args.size()==2) {
        // mock scripts can move without it.
        if (state_ == "FAULT") emit(id, "rejected", "fault_latched");
        else if (active_id_) emit(id, "rejected", "busy");
        else { armed_ = true; emit(id, "completed"); }
    // reset sets x,y and current heading to 0
    } else if (cmd == "RESET_POSE" && args.size()==2) {
        if (active_id_) emit(id, "rejected", "busy");
        else if (state_ == "FAULT") emit(id, "rejected", "fault_latched");
        else {
            x_ = y_ = heading_ = 0;
            armed_ = false;
            emit(id, "completed");
        }
    // MOCk emits potential movements and their expected returned values without mapping to pins
    } else if (cmd == "MOCK" && args.size()==5 && (args[3]=="L" || args[3]=="R")) {
        // fault injections let us exercise the state machine without any wires.
        int i = args[3]=="L" ? 0 : 1;
	// set of test commands
        if (args[2]=="WD" && (args[4]=="0" || args[4]=="1")) {
            wd_[i] = args[4]=="1";
            if (wd_[i]) fail("wheel_drop");
            emit(id, "completed");
        } else if (args[2]=="STALL" && (args[4]=="0" || args[4]=="1")) {
            stalled_[i] = args[4]=="1";
            emit(id, "completed");
        } else if (args[2]=="RATE" && integer(args[4], n) && n>=1 && n<=200) {
            rate_[i] = n/100.0;
            emit(id, "completed");
        } else emit(id, "rejected", "invalid_mock");

    } else emit(id, "rejected", "invalid_command");
}


// called by the main loop even if python hasnt sent another command
void Motion::tick(double dt) {
    // check for faults and failures
    if (!active_id_ || dt<=0) return;
    if (wd_[0] || wd_[1]) { fail("wheel_drop"); return; }

    elapsed_ += dt;
    if (elapsed_ >= deadline_s_) { fail("movement_timeout"); return; }

    double travel[2] = {0, 0};
    bool no_progress = false;
    for (int i=0; i<2; ++i) {
        if (!remaining(i)) continue;

        // sim encoder edges build up, only need leftover
        if (!stalled_[i]) fractional_[i] += c_.ticks_per_second * rate_[i] * dt;
        std::int64_t steps = static_cast<std::int64_t>(fractional_[i]);
        fractional_[i] -= steps;
        steps = std::min<long long>(steps,
            std::llabs(target_[i]) - std::llabs(count_[i]-start_[i]));

        int sign = target_[i]<0 ? -1 : 1;
        count_[i] += sign*steps;
        travel[i] = sign*steps*c_.circumference_m / (i==0 ? c_.left_cpr : c_.right_cpr);
        quiet_[i] = steps ? 0 : quiet_[i]+dt;
        if (remaining(i) && quiet_[i]>=c_.stall_s) no_progress = true;
    }

    // differential-drive odometry: average distance and difference in wheel travel
    // logic sourced from two wheel odometry tutorial, adapted to roomba and config
    double ds = (travel[0]+travel[1]) / 2.0;
    double da = (travel[1]-travel[0]) / c_.track_m;
    double scale = std::abs(da)<1e-12 ? 1.0 : std::sin(da/2)/(da/2);
    x_ += ds*scale*std::cos(heading_+da/2);
    y_ += ds*scale*std::sin(heading_+da/2);
    heading_ = wrap(heading_+da);
    
    // check for progress
    if (no_progress) { fail("encoder_no_progress"); return; }
    // calculate progress
    double progress[2];
    for (int i=0; i<2; ++i) {
        progress[i] = target_[i]==0 ? 1.0 :
            double(std::llabs(count_[i]-start_[i])) / std::llabs(target_[i]);
    }
    // make sure both wheels move appropriately
    if (elapsed_>.3 && std::abs(progress[0]-progress[1])>c_.mismatch_fraction) {
        fail("wheel_mismatch");
        return;
    }
    // finish move with no remaining set idle and complete
    if (!remaining(0) && !remaining(1)) {
        std::int64_t old = active_id_;
        active_id_ = 0;
        state_ = "IDLE";
        emit(old, "completed");
    }
}

// stop all no more inputs allowed
void Motion::shutdown() {
    armed_ = false;
    std::int64_t old = active_id_;
    active_id_ = 0;
    state_ = "IDLE";
    if (old) emit(old, "cancelled", "input_closed");
}
