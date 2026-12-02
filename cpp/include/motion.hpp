#ifndef MOTION_HPP
#define MOTION_HPP
#include <functional>
#include <string>
#include <vector>
#include <cstdint>
#include "gpio_backend.hpp"

// COSC303 direct-wheel-control prototype. GPIO feedback is never simulated.
// setup config with defaults
struct Config {
    double grid_m = .3302, circumference_m = .2285, track_m = .23256875;
    double left_cpr = 254, right_cpr = 254, ticks_per_second = 1000;
    double timeout_s = 10, stall_s = .5, mismatch_fraction = .25;
    double hardware_seconds_per_m = 60;
    double ccw_turn_scale = 1.0; // empirical CCW effective-track multiplier
    double left_duty = .40, right_duty = .45, max_duty = .60;
    double sync_gain_per_m = 8, sync_max_trim = .20, ramp_s = .25;
    static Config load(const std::string& path);
};

// setup motion class which handles input commands, output, tick, and stop
class Motion {
public:

    // main supplies the function that prints replies to Python.
    typedef std::function<void(const std::string&)> Output;
    Motion(const Config& config, Output output, GpioBackend* hardware = nullptr);
    void command(const std::string& line);
    void tick(double seconds);
    void shutdown();

private:
    Config c_;
    Output out_;
    GpioBackend* hw_;
    bool armed_ = false;
    std::int64_t raw_[2] = {0, 0};
    std::int64_t edge_total_[2] = {0, 0};
    double deadline_s_ = 0;
    double odometry_track_m_ = 0;
    std::string state_ = "IDLE", fault_;
    std::int64_t last_id_ = 0, active_id_ = 0;

    // index 0 is left and 1 is right targets belong to the running command
    std::int64_t count_[2] = {0, 0}, start_[2] = {0, 0}, target_[2] = {0, 0};

    // setup diff between wheels
    double fractional_[2] = {0, 0}, rate_[2] = {1, 1}, quiet_[2] = {0, 0};

    // wheel drop switch and stalled movement arrays
    bool wd_[2] = {false, false}, stalled_[2] = {false, false};

    // handle timing
    // direction and cureent position
    double elapsed_ = 0, x_ = 0, y_ = 0, heading_ = 0;

    // print function for status emit
    void emit(std::int64_t id, const std::string& status, const std::string& error = "");
    void fail(const std::string& fault);
    bool remaining(int i) const;

    // start
    void begin(std::int64_t id, double left_m, double right_m, double effective_track_m);
    void refresh_hardware();
    void drive_hardware();
};
#endif
