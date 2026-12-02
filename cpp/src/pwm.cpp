#include "pwm.hpp"
#include <glob.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <fstream>
#include <iterator>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <chrono>
#include <thread>

namespace {

// read the pwm settings from the kernel files
std::string read_text(const std::string& path) {
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f) throw std::runtime_error("pwm_read: " + path);
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

// write the setting and check that the whole value was sent
void put(const std::string& path, const std::string& value) {
    int fd = open(path.c_str(), O_WRONLY | O_CLOEXEC | O_TRUNC);
    if (fd < 0) throw std::runtime_error("pwm_open: " + path + ": " + std::strerror(errno));
    const std::string s = value + "\n";
    ssize_t n;
    do {
        n = write(fd, s.data(), s.size());
    } while (n < 0 && errno == EINTR);
    int saved = errno;
    close(fd);
    if (n != ssize_t(s.size())) throw std::runtime_error("pwm_write: " + path + ": " + std::strerror(saved));
}

// check file exists
bool exists(const std::string& path) {
    return access(path.c_str(), F_OK) == 0;
}

// make sure this is the expected two channel pwm controller
bool compatible(const std::string& chip) {
    try {
        return read_text(chip + "/device/of_node/compatible").find("brcm,bcm2835-pwm") != std::string::npos &&
               std::stoul(read_text(chip + "/npwm")) == 2;
    } catch (...) {
        return false;
    }
}

// find pwm chip without assuming the chip number
std::string detect() {
    glob_t paths = {};
    std::string found;
    int rc = glob("/sys/class/pwm/pwmchip*", 0, nullptr, &paths);
    if (rc == 0)
        for (unsigned i = 0; i < paths.gl_pathc; ++i)
            if (compatible(paths.gl_pathv[i])) {
                if (!found.empty()) {
                    globfree(&paths);
                    throw std::runtime_error("multiple_pwm_chips_use_--pwm-chip");
                }
                found = paths.gl_pathv[i];
            }
    globfree(&paths);
    if (found.empty()) throw std::runtime_error("no_bcm2835_pwm_enable_pwm-2chan_overlay_and_reboot");
    return found;
}
}

// setup pwm controller and lock it so another process cant use it
SysfsPwm::SysfsPwm(const std::string& chip, const std::string& lock_path)
    : chip_(chip.empty() ? detect() : chip) {
    if (!compatible(chip_)) throw std::runtime_error("pwm_chip_must_be_two_channel_bcm2835");
    lock_fd_ = open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (lock_fd_ < 0) throw std::runtime_error("pwm_lock_open_run_with_sudo");
    if (flock(lock_fd_, LOCK_EX | LOCK_NB) < 0) {
        close(lock_fd_);
        lock_fd_ = -1;
        throw std::runtime_error("another_motion_pwm_process_running");
    }
}

// load configurations
void SysfsPwm::initialize() {
    if (ready_) throw std::runtime_error("pwm_already_initialized");
    try {

        // Validate BOTH channels before changing either. Do not seize an enabled
        // channel belonging to another service. This robot must own both PWMs.
        for (int i = 0; i < 2; ++i) {
            std::string p = chip_ + "/pwm" + std::to_string(i);
            if (exists(p) && std::stoi(read_text(p + "/enable")) != 0)
                throw std::runtime_error("pwm_channel_already_enabled_stop_other_owner_first");
        }
        for (int i = 0; i < 2; ++i) {
            std::string p = chip_ + "/pwm" + std::to_string(i);
            if (!exists(p)) {
                put(chip_ + "/export", std::to_string(i));
                for (int attempt = 0; attempt < 100 && !exists(p + "/enable"); ++attempt)
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            touched_[i] = true;
            put(p + "/enable", "0");
            put(p + "/duty_cycle", "0");
            put(p + "/period", std::to_string(period_ns));
            put(p + "/polarity", "normal");

            // Enabled at zero duty gives a defined LOW. Disabled PWM alone does
            // not guarantee a LOW output on every driver; STBY is the stop gate.
            put(p + "/enable", "1");
            last_[i] = 0;
        }
        ready_ = true;
    } catch (...) {
        cleanup();
        throw;
    }
}

// set left and right speed as duty fractions
void SysfsPwm::set(double left, double right) {
    if (!ready_) throw std::runtime_error("pwm_not_initialized");
    double duty[2] = {left, right};
    for (double d : duty)
        if (!std::isfinite(d) || d < 0 || d > 1) throw std::runtime_error("invalid_pwm_duty");

    // Any write failure propagates; GpioBackend drops STBY before rethrowing.
    for (int i = 0; i < 2; ++i)
        if (duty[i] != last_[i]) {
            put(chip_ + "/pwm" + std::to_string(i) + "/duty_cycle",
                std::to_string(std::llround(duty[i] * period_ns)));
            last_[i] = duty[i];
        }
}

// stop motion and disable both pwm channels
void SysfsPwm::cleanup() noexcept {
    for (int i = 0; i < 2; ++i)
        if (touched_[i]) {
            const std::string p = chip_ + "/pwm" + std::to_string(i);
            try {
                put(p + "/duty_cycle", "0");
            } catch (...) {
            }
            try {
                put(p + "/enable", "0");
            } catch (...) {
            }

            // Leave exported and disabled for inspection/restart.
            touched_[i] = false;
        }
    ready_ = false;
}

// close connection
SysfsPwm::~SysfsPwm() {
    cleanup();
    if (lock_fd_ >= 0) close(lock_fd_);
}
