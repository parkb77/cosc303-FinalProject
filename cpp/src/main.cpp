// stdin is the command pipe from Python. stdout is ONLY for JSON replies.
#include "motion.hpp"
#include <algorithm>
#include <poll.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <memory>
#include <thread>

namespace {
volatile std::sig_atomic_t stopping = 0;

void signal_stop(int) {
    stopping = 1;
}
}

// ingest argv and config
int main(int argc, char** argv) {

    // stop motion on a closed pipe or shutdown signal
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, signal_stop);
    std::signal(SIGTERM, signal_stop);
    try {
        std::string backend = "mock", config = "config/mock.conf", chip = "/dev/gpiochip0";
        bool encoders = false, motors = false, pwm_check = false;
        std::string pwm_chip;
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            if (a == "--pwm-check")
                pwm_check = true;
            else if (a == "--encoders-verified")
                encoders = true;
            else if (a == "--enable-motors")
                motors = true;
            else if ((a == "--backend" || a == "--config" || a == "--chip" || a == "--pwm-chip") &&
                     i + 1 < argc) {
                std::string v = argv[++i];
                if (a == "--backend")
                    backend = v;
                else if (a == "--config")
                    config = v;
                else if (a == "--chip")
                    chip = v;
                else
                    pwm_chip = v;
            } else
                throw std::runtime_error("invalid_arguments");
        }
        if (backend != "mock" && backend != "gpio") throw std::runtime_error("invalid_backend");
        if (motors && !encoders) throw std::runtime_error("motors_require_verified_encoder_inputs");
        if (backend == "mock" && (encoders || motors))
            throw std::runtime_error("hardware_flags_require_gpio");
        if (pwm_check && (backend != "gpio" || motors))
            throw std::runtime_error("pwm_check_requires_gpio_without_--enable-motors");
        if (backend == "mock" && !pwm_chip.empty()) throw std::runtime_error("pwm_chip_requires_gpio");

        // load configurations
        Config c = Config::load(config);

        // Destruction order: GPIO lowers STBY before PWM resources disappear.
        // setup pwm first so gpio can shut down before it gets cleaned up
        std::unique_ptr<SysfsPwm> pwm;
        std::unique_ptr<GpioBackend> gpio;

        // setup the real pins only when gpio backend was requested
        if (backend == "gpio") {
            if (motors || pwm_check) pwm.reset(new SysfsPwm(pwm_chip));
            gpio.reset(new GpioBackend(chip, encoders, motors, pwm.get()));
            if (encoders)
                std::cerr << "Encoder GPIO: left=" << gpio->encoder_pin(false)
                          << ", right=" << gpio->encoder_pin(true) << "\n";
            if (pwm) {
                pwm->initialize();
                std::cerr << "Hardware PWM: " << pwm->chip() << " 20000 Hz\n";
            }
        }

        // separate logic check with VM disconnected
        if (pwm_check) {
            std::cerr << "LOGIC CHECK: VM MUST BE DISCONNECTED. STBY held LOW.\n"
                         "For 10 seconds PWMA=35%, PWMB=45%; expected DC averages about 1.16V/1.49V.\n";
            auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (!stopping && std::chrono::steady_clock::now() < until) {
                Feedback f = gpio->poll();
                if (f.wd_edge || f.wd[0] || f.wd[1])
                    throw std::runtime_error("pwm_check_wheel_drop_support_both_wheels_and_retry");
                pwm->set(.35, .45);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            gpio->stop();
            std::cerr << "PWM check finished: STBY LOW, duties zero.\n";
            return 0;
        }
        Motion m(c, [](const std::string& s) { std::cout << s << std::endl; }, gpio.get()); // flush so python sees it right away

        // handle timing
        typedef std::chrono::steady_clock Clock;
        auto previous = Clock::now();
        std::string pending;
        bool discard = false;
        while (!stopping && std::cout.good()) {

            // wait 10 ms blocking getline here would stop the wheels
            // whenever python thinking instead of sending a new command.
            pollfd input = {STDIN_FILENO, POLLIN, 0};
            int result = poll(&input, 1, 10);

            // error handling
            if (result < 0 && errno != EINTR) throw std::runtime_error("poll_failed");

            // read actual input
            if (result > 0 && (input.revents & (POLLIN | POLLHUP))) {
                char buffer[1024];
                ssize_t n = read(STDIN_FILENO, buffer, sizeof buffer);
                if (n == 0) {
                    m.shutdown();
                    return 0;
                }
                if (n < 0 && errno != EINTR) throw std::runtime_error("read_failed");

                // reading can be half a line or several whole commands.
                for (ssize_t i = 0; i < n; ++i) {
                    if (buffer[i] == '\n') {
                        if (discard)
                            m.command("0");
                        else
                            m.command(pending);
                        pending.clear();
                        discard = false;
                    } else if (!discard) {
                        pending += buffer[i];
                        if (pending.size() > 256) {
                            pending.clear();
                            discard = true;
                        }
                    }
                }
            }
            auto now = Clock::now();
            double dt = std::chrono::duration<double>(now - previous).count();
            previous = now;

            // Integrate bounded virtual steps; elapsed real time includes scheduling delays.
            // Huge host stalls fail the move rather than simulating unlimited catch-up.
            if (gpio || dt > 1)
                m.tick(dt);
            else
                while (dt > 0) {
                    double step = std::min(dt, .01);
                    m.tick(step);
                    dt -= step;
                }
        }

        // stop motion
        m.shutdown();
        return stopping ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
}
