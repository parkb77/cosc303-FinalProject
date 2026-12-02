#include "gpio_backend.hpp"
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <sstream>
#include <cmath>

namespace {

// Current user wiring: left BCM4/physical7, right BCM26/physical37.
const unsigned left_encoder = 4, right_encoder = 26;

// pin order for direction, standby, WD, and both encoder inputs
const unsigned pins[] = {17, 27, 22, 23, 24, 5, 6, left_encoder, right_encoder};
const std::uint64_t outputs = 0x1f, standby = 1ULL << 4, wd_mask = 3ULL << 5;

// error handling
void error(const char* what) {
    throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
}
}

// setup gpio request and keep all drive outputs low at startup
GpioBackend::GpioBackend(const std::string& chip, bool encoders, bool enabled, PwmOutput* pwm)
    : pwm_(pwm), motors_enabled_(enabled), encoders_verified_(encoders) {
    if (enabled && !pwm_) throw std::runtime_error("motors_require_hardware_pwm");
    if (enabled && !encoders) throw std::runtime_error("motors_require_verified_encoder_inputs");
    int chipfd = open(chip.c_str(), O_RDONLY | O_CLOEXEC);
    if (chipfd < 0) error("open_gpio");
    gpio_v2_line_request r = {};
    r.num_lines = encoders ? 9 : 7;
    for (unsigned i = 0; i < r.num_lines; ++i)
        r.offsets[i] = pins[i];
    std::strcpy(r.consumer, "roomba-motion-v3");
    r.event_buffer_size = 1024;
    r.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED |
                     GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING;
    r.config.num_attrs = encoders ? 3 : 2;
    r.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_FLAGS;
    r.config.attrs[0].attr.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    r.config.attrs[0].mask = outputs;
    r.config.attrs[1].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    r.config.attrs[1].attr.values = 0;
    r.config.attrs[1].mask = outputs;

    // only request rising edges for encoders, WD still uses both edges
    if (encoders) {
        r.config.attrs[2].attr.id = GPIO_V2_LINE_ATTR_ID_FLAGS;
        r.config.attrs[2].attr.flags =
            GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED | GPIO_V2_LINE_FLAG_EDGE_RISING;
        r.config.attrs[2].mask = 3ULL << 7;
    }
    int rc = ioctl(chipfd, GPIO_V2_GET_LINE_IOCTL, &r);
    int saved = errno;
    close(chipfd);
    errno = saved;
    if (rc < 0) error("request_gpio_stop_other_gpio_programs_first");
    fd_ = r.fd;
    if (fcntl(fd_, F_SETFL, O_NONBLOCK) < 0) {
        close(fd_);
        fd_ = -1;
        error("nonblocking_gpio");
    }
}

// stop motion and release gpio on exit
GpioBackend::~GpioBackend() {
    if (fd_ >= 0) {
        gpio_v2_line_values v = {};
        v.mask = outputs;

        // Best effort on exit; the external STBY pull-down is still required.
        ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &v);
        if (pwm_) {
            try {
                pwm_->set(0, 0);
            } catch (...) {
            }
        }
        close(fd_);
    }
}

// write output bits and remember what was set
void GpioBackend::write(std::uint64_t bits) {
    gpio_v2_line_values v = {};
    v.mask = outputs;
    v.bits = bits & outputs;
    if (ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0) error("write_gpio");
    written_ = v.bits;
}

// stop motion
void GpioBackend::stop() {

    // Remove bridge drive FIRST, even when the PWM device has failed.
    write(0);
    duty_[0] = duty_[1] = 0;
    if (pwm_) pwm_->set(0, 0);
}

// read actual input
Feedback GpioBackend::poll() {
    Feedback f;

    // Bounded drain prevents noise/event floods from monopolizing the control loop.
    for (unsigned batch = 0; batch < 64; ++batch) {
        gpio_v2_line_event events[64];
        ssize_t n = read(fd_, events, sizeof events);
        if (n < 0) {
            if (errno == EAGAIN) break;
            if (errno == EINTR) continue;
            error("read_gpio_events");
        }
        if (n == 0 || n % sizeof(events[0])) throw std::runtime_error("invalid_gpio_events");

        // A WD safety event takes priority over encoder diagnostics. Both-edge
        // IRQ handling can report the contact's returned LOW after a short HIGH.
        // A falling event therefore also latches: do not wait for debounce or
        // require the current level to remain HIGH before removing drive.
        for (unsigned i = 0; i < unsigned(n / sizeof(events[0])); ++i) {
            const auto& e = events[i];
            if (e.offset == 5 || e.offset == 6) {
                wd_trip_ = true;
                stop();
            }
        }
        for (unsigned i = 0; i < unsigned(n / sizeof(events[0])); ++i) {
            const auto& e = events[i];
            if (e.offset == 5 || e.offset == 6) continue;
            int wheel = e.offset == left_encoder ? 0 : e.offset == right_encoder ? 1 : -1;
            if (wheel < 0 || e.id != GPIO_V2_LINE_EVENT_RISING_EDGE) {
                stop();
                throw std::runtime_error("unexpected_gpio_event");
            }

            // line_seqno detects lost/duplicate encoder records without treating
            // a request-wide WD IRQ sequence discontinuity as encoder loss.
            const std::uint32_t expected = std::uint32_t(encoder_seq_[wheel] + 1);
            if (e.line_seqno != expected) {
                stop();
                std::ostringstream message;
                message << "gpio_encoder_event_loss: offset=" << e.offset << " expected_line=" << expected
                        << " received_line=" << e.line_seqno << " request_seq=" << e.seqno
                        << " timestamp_ns=" << e.timestamp_ns;
                throw std::runtime_error(message.str());
            }
            encoder_seq_[wheel] = e.line_seqno;
            ++edges_[wheel];
        }
        if (batch == 63) throw std::runtime_error("gpio_event_flood");
    }
    f.wd_edge = wd_trip_;
    gpio_v2_line_values v = {};
    v.mask = wd_mask;
    if (ioctl(fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) error("read_wd");
    f.wd[0] = (v.bits & (1ULL << 5)) != 0;
    f.wd[1] = (v.bits & (1ULL << 6)) != 0;
    f.edges[0] = edges_[0];
    f.edges[1] = edges_[1];
    if (f.wd_edge || f.wd[0] || f.wd[1]) stop();
    return f;
}

// check direction and speed then enable the requested wheels
void GpioBackend::drive(int left, int right, double ld, double rd) {
    if ((left || right) && !motors_enabled_) throw std::runtime_error("hardware_motion_disabled");
    if (!left && !right) {
        stop();
        return;
    }
    if (left < -1 || left > 1 || right < -1 || right > 1 || !std::isfinite(ld) || !std::isfinite(rd) ||
        ld < 0 || rd < 0 || ld > .65 || rd > .65) {
        stop();
        throw std::runtime_error("invalid_drive_duty_or_direction");
    }

    // PWM switches in hardware; these GPIOs change only direction and STBY.
    std::uint64_t bits = standby;
    if (left) bits |= 1ULL << (left > 0 ? 1 : 0);
    if (right) bits |= 1ULL << (right > 0 ? 3 : 2);
    const bool changed = bits != written_;
    try {
        if (changed) write(bits & ~standby);
        Feedback f = poll();
        if (f.wd_edge || f.wd[0] || f.wd[1]) return;

        // Keep an inactive wheel's direction inputs LOW; PWM LOW also applies
        // short brake on this driver while the other channel runs. Global stop
        // uses STBY LOW (coast), regardless of PWM state.
        pwm_->set(left ? ld : 0, right ? rd : 0);
        duty_[0] = left ? ld : 0;
        duty_[1] = right ? rd : 0;
        if (changed) write(bits);
    } catch (...) {

        // A PWM error must never leave the bridge enabled.
        try {
            write(0);
        } catch (...) {
        }
        duty_[0] = duty_[1] = 0;
        try {
            pwm_->set(0, 0);
        } catch (...) {
        }
        throw;
    }
}

// return the pin used for the selected encoder
unsigned GpioBackend::encoder_pin(bool right) const {
    return right ? right_encoder : left_encoder;
}
