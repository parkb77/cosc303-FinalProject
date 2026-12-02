// Kernel-call double: verifies GPIO wiring, edge counting, and stop behavior.
// No real GPIO devices or motors are accessed. Linked with --wrap=ioctl.
#include "gpio_backend.hpp"
#include "motion.hpp"
#include "driver_check.hpp"
#include <linux/gpio.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstdarg>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
int writer = -1;
unsigned nlines = 0;
std::uint64_t wd = 0, outputs = 0;
std::uint32_t sequence = 0;
std::uint32_t line_sequence[54] = {};
std::vector<std::uint64_t> writes;

// record duty in the test instead of sending it to real pins
struct FakePwm : PwmOutput {
    double l = 0, r = 0;
    bool broken = false;

    void set(double left, double right) override {
        if (broken) throw std::runtime_error("injected_pwm_write_failure");
        l = left;
        r = right;
    }
} pwm;

// error handling
void check(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}

// send an encoder or WD event through the fake input pipe
void edge(unsigned pin, bool rising = true, bool skip = false, bool request_gap_only = false) {
    gpio_v2_line_event e = {};
    if (skip) {
        ++sequence;
        ++line_sequence[pin];
    }
    if (request_gap_only) ++sequence;
    e.seqno = ++sequence;
    e.offset = pin;
    e.line_seqno = ++line_sequence[pin];
    e.id = rising ? GPIO_V2_LINE_EVENT_RISING_EDGE : GPIO_V2_LINE_EVENT_FALLING_EDGE;
    check(write(writer, &e, sizeof e) == sizeof e, "write fake edge");
}
}

// fake kernel calls so the wiring and stop behavior can be tested
extern "C" int __wrap_ioctl(int, unsigned long request, ...) {
    va_list args;
    va_start(args, request);
    void* ptr = va_arg(args, void*);
    va_end(args);
    if (request == GPIO_V2_GET_LINE_IOCTL) {
        auto* r = static_cast<gpio_v2_line_request*>(ptr);
        check(r->offsets[0] == 17 && r->offsets[4] == 24 && r->offsets[5] == 5 && r->offsets[6] == 6,
              "GPIO offsets");
        check(r->config.attrs[0].mask == 0x1f, "output direction mask");
        check(r->config.attrs[1].attr.values == 0, "startup all LOW");
        nlines = r->num_lines;
        if (nlines == 9) check(r->offsets[7] == 4 && r->offsets[8] == 26, "ENC pins");
        if (writer >= 0) close(writer);
        int ends[2];
        check(pipe2(ends, O_NONBLOCK | O_CLOEXEC) == 0, "fake event pipe");
        r->fd = ends[0];
        writer = ends[1];
        sequence = 0;
        wd = outputs = 0;
        writes.clear();
        std::memset(line_sequence, 0, sizeof line_sequence);
        return 0;
    }
    auto* v = static_cast<gpio_v2_line_values*>(ptr);
    if (request == GPIO_V2_LINE_GET_VALUES_IOCTL) {
        v->bits = wd;
        return 0;
    }
    if (request == GPIO_V2_LINE_SET_VALUES_IOCTL) {
        check(v->mask == 0x1f, "only motor outputs writable");
        outputs = v->bits;
        writes.push_back(outputs);
        return 0;
    }
    throw std::runtime_error("unexpected ioctl");
}

// run gpio tests without any hardware connected
int main() {
    try {
        {
            GpioBackend monitor("/dev/null", false, false);
            check(nlines == 7, "monitor does not request ENC pins");
            bool rejected = false;
            try {
                monitor.drive(1, 0);
            } catch (...) {
                rejected = true;
            }
            check(rejected && outputs == 0, "monitor cannot drive");
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            check(gpio.poll().edges[0] == 0, "no fake encoder progress");
            gpio.drive(1, 1);
            check(outputs == 0x1a, "both logical forward use tested negative polarity");
            check((writes[writes.size() - 2] & 16) == 0, "direction set before STBY high");
            edge(4);
            edge(4);
            edge(26);
            auto f = gpio.poll();
            check(f.edges[0] == 2 && f.edges[1] == 1, "rising-edge counts");
            edge(5);
            edge(5, false); // transient drop; present level already LOW
            f = gpio.poll();
            check(f.wd_edge && outputs == 0, "brief WD event stops drive");
            gpio.drive(1, 1);
            check(outputs == 0, "drop stays latched inside backend");
            gpio.clear_drop();
            gpio.drive(-1, 0);
            check(outputs == 0x11, "left reverse, right coast");
            wd = 1ULL << 6;
            check(gpio.poll().wd[1] && outputs == 0, "right WD level stops both");
            wd = 0;
            edge(4, true, true);
            bool rejected = false;
            try {
                gpio.poll();
            } catch (...) {
                rejected = true;
            }
            check(rejected, "event loss detected");
        }
        check(outputs == 0, "destructor disables");

        // User regression: first WD event is falling, request seq jumps 64->65,
        // but its own line_seqno is 1. Must fail MOVE as wheel_drop, not exit.
        for (unsigned pin : {5u, 6u}) {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            std::string response;
            Motion m(Config(), [&](const std::string& s) { response = s; }, &gpio);
            m.command("1 ARM");
            m.command("2 MOVE 1");
            check(outputs != 0, "WD regression begins with motors running");
            sequence = 63;
            edge(pin, false, false, true); // seq=65,line_seq=1,id=2; level LOW
            m.tick(.01);
            check(outputs == 0 && response.find("\"fault\":\"wheel_drop\"") != std::string::npos,
                  "WD request sequence gap becomes normal latched wheel_drop");
            m.command("3 ARM");
            check(response.find("fault_latched") != std::string::npos, "WD remains latched");
            wd = 1ULL << (pin == 5 ? 5 : 6);
            m.command("4 CLEAR_FAULT");
            check(response.find("wheel_drop_active") != std::string::npos, "cannot clear WD while HIGH");
            wd = 0;
            m.command("5 CLEAR_FAULT");
            check(response.find("\"state\":\"IDLE\"") != std::string::npos && outputs == 0,
                  "fault reset keeps outputs off");
            m.command("6 MOVE 1");
            check(response.find("not_armed") != std::string::npos, "reset still requires rearm");
            m.command("7 ARM");
            m.command("8 MOVE 1");
            check(outputs != 0, "WD reset then rearm resumes acceptance");
            m.shutdown();
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);

            // Global ordering across different inputs is not encoder continuity.
            edge(4);
            sequence = 0;
            edge(26);
            auto f = gpio.poll();
            check(f.edges[0] == 1 && f.edges[1] == 1, "independent encoder sequence streams");
            gpio.drive(1, 1);
            edge(4, true, true);
            bool rejected = false;
            try {
                gpio.poll();
            } catch (const std::exception& e) {
                rejected = std::string(e.what()).find("gpio_encoder_event_loss") != std::string::npos;
            }
            check(rejected && outputs == 0, "real per-encoder loss remains fatal and disables immediately");
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            Config c;
            std::string response;
            Motion m(c, [&](const std::string& s) { response = s; }, &gpio);
            m.command("1 ARM");
            m.command("2 MOVE 1");
            const int target = int(c.grid_m * c.left_cpr / c.circumference_m + .5);
            for (int i = 0; i < target; ++i) {
                edge(4);
                edge(26);
            }
            m.tick(.1);
            check(outputs == 0 && response.find("\"status\":\"completed\"") != std::string::npos,
                  "real edge target completes and stops");
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            Config c;
            c.stall_s = .05;
            std::string response;
            Motion m(c, [&](const std::string& s) { response = s; }, &gpio);
            m.command("1 ARM");
            m.command("2 MOVE 1");
            m.tick(.1);
            check(outputs == 0 && response.find("encoder_no_progress") != std::string::npos,
                  "missing real feedback faults, never simulates progress");
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            Config c;
            std::vector<std::string> responses;
            Motion motion(c, [&](const std::string& s) { responses.push_back(s); }, &gpio);
            motion.command("1 MOVE 1");
            check(responses.back().find("not_armed") != std::string::npos, "GPIO requires ARM");
            motion.command("2 ARM");
            motion.command("3 MOVE 1");
            check(outputs != 0, "armed physical command drives");
            motion.tick(.1);
            check(responses.back().find("accepted") != std::string::npos, "no synthetic completion");
            edge(4);
            edge(26);
            motion.tick(.01);
            motion.command("4 GET_STATE");
            check(responses.back().find("\"left_count\":1") != std::string::npos,
                  "real event advances count");
            edge(6);
            motion.tick(.01);
            check(outputs == 0 && responses.back().find("wheel_drop") != std::string::npos,
                  "WD fails active command");
            motion.command("5 CLEAR_FAULT");
            motion.command("6 ARM");
            motion.command("7 MOVE 1");
            motion.tick(.3);
            check(outputs == 0 && responses.back().find("control_loop_stall") != std::string::npos,
                  "scheduler stall disables");
            motion.shutdown();
        }
        {
            GpioBackend monitor("/dev/null", false, false);
            std::string response;
            Motion m(Config(), [&](const std::string& s) { response = s; }, &monitor);
            m.command("1 MOVE 1");
            check(outputs == 0 && response.find("hardware_motion_disabled") != std::string::npos,
                  "monitor rejects MOVE");
            m.command("2 MOCK WD L 1");
            check(response.find("mock_only") != std::string::npos, "GPIO rejects simulated sensors");
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            gpio.drive(1, 1, .4, .45);
            check(pwm.l == .4 && pwm.r == .45, "independent PWM duties");
            pwm.broken = true;
            bool failed = false;
            try {
                gpio.drive(1, 1, .3, .4);
            } catch (...) {
                failed = true;
            }
            check(failed && outputs == 0, "PWM write failure drops STBY immediately");
            pwm.broken = false;
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            Config c;
            std::string response;
            Motion m(c, [&](const std::string& s) { response = s; }, &gpio);
            m.command("1 ARM");
            m.command("2 MOVE 1");
            check(pwm.l == 0 && pwm.r == 0, "motion begins with zero duty ramp");
            m.tick(.1);
            check(pwm.l > 0 && pwm.l < c.left_duty, "soft start ramps duty");
            m.tick(.15);
            for (int i = 0; i < 10; ++i)
                edge(4);
            m.tick(.01);
            check(pwm.l < c.left_duty && pwm.r == c.right_duty, "leading wheel is slowed");
            for (int i = 0; i < 20; ++i)
                edge(26);
            m.tick(.01);
            check(pwm.l == c.left_duty && pwm.r < c.right_duty, "correction follows the leading wheel");
            m.command("3 STOP");
            check(outputs == 0 && pwm.l == 0 && pwm.r == 0, "STOP clears duty and STBY");
            m.command("4 ARM");
            m.command("5 TURN CW 1");
            m.tick(.2);
            m.tick(.05);
            for (int i = 0; i < 8; ++i)
                edge(26);
            m.tick(.01);
            check(pwm.r < c.right_duty, "turn synchronization uses travel magnitude");
            check((outputs & 0xf) == 6, "CW uses opposite wheel polarities");
            m.shutdown();
        }
        {
            GpioBackend gpio("/dev/null", true, true, &pwm);
            std::string response;
            DriverCheck bench(gpio, [&](const std::string& s) { response = s; });
            bench.command("left");
            check(outputs == 0, "bench requires ARM");
            bench.command("arm");
            bench.command("zero");
            check(outputs == 0x1a && pwm.l == 0 && pwm.r == 0, "bench zero-duty stage");
            for (int i = 0; i < 20; ++i)
                bench.tick(.1);
            check(outputs == 0, "bench pulse timeout without encoder progress");
            bench.command("left");
            check(outputs == 0, "bench re-arm every pulse");
            bench.command("arm");
            bench.command("left");
            check(outputs == 0x12 && pwm.l == .5 && pwm.r == 0, "bench LEFT isolates A");
            bench.command("stop");
            bench.command("arm");
            bench.command("right");
            check(outputs == 0x18 && pwm.l == 0 && pwm.r == .5, "bench RIGHT isolates B");
            edge(5, false, false, true);
            bench.tick(.01);
            check(outputs == 0 && pwm.l == 0 && pwm.r == 0, "bench WD has immediate priority");
            bench.command("arm");
            check(response.find("REJECT") != std::string::npos, "bench WD stays latched");
            wd = 1ULL << 5;
            bench.command("reset");
            check(response.find("REJECT") != std::string::npos, "bench reset rejects high WD");
            wd = 0;
            bench.command("reset");
            bench.command("arm");
            bench.command("both");
            check(outputs == 0x1a && pwm.l == .5 && pwm.r == .5, "bench BOTH after reset and rearm");
            bench.tick(.3);
            check(outputs == 0, "bench scheduler-stall stop");
            bench.command("arm");
            bench.command("both");
            bench.shutdown();
            check(outputs == 0 && pwm.l == 0 && pwm.r == 0, "bench EOF/shutdown clears outputs");
        }
        close(writer);
        writer = -1;
        std::cout
            << "PASS: GPIO configuration, monitor gate, polarity, raw edges, brief WD latch,\n"
            << "WD falling-edge/global-gap regression, per-encoder event loss,\n"
            << "real-feedback movement, scheduler stall, PWM failure, ramp, synchronization and shutdown.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
