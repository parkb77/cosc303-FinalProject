#include "driver_check.hpp"
#include "pwm.hpp"
#include <poll.h>
#include <unistd.h>
#include <csignal>
#include <chrono>
#include <cerrno>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
volatile std::sig_atomic_t ending = 0;

// shutdown flag for signal handling
void finish(int) {
    ending = 1;
}
}

// ingest argv and config
int main(int argc, char** argv) {
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, finish);
    std::signal(SIGTERM, finish);
    if (argc != 2 ||
        (std::string(argv[1]) != "--logic-only" && std::string(argv[1]) != "--no-motors-connected")) {
        std::cerr << "Usage: driver_check --logic-only OR --no-motors-connected\n"
                     "Home: VM disconnected. Lab: current-limited supply, no motors.\n";
        return 2;
    }
    try {
        const bool logic = std::string(argv[1]) == "--logic-only";

        // GPIO lifetime ends FIRST, so STBY is removed before PWM cleanup.
        SysfsPwm pwm;
        GpioBackend gpio("/dev/gpiochip0", true, true, &pwm);
        pwm.initialize();
        std::cerr
            << (logic
                    ? "LOGIC ONLY: keep VM disconnected.\n"
                    : "DRIVER ONLY: disconnect ALL motor output leads at the board; use a current-limited supply.\n")
            << "Mode flags describe the required setup; software cannot detect connected power/motors.\n"
               "Fixed 50% duty, 2-second maximum. WD interlock and explicit re-arm retained.\n"
               "No encoder-stall check: this tool is ONLY for disconnected-motor diagnosis.\n";

        // start the separate bench test controller
        DriverCheck check(gpio, [](const std::string& s) { std::cout << s << std::endl; });
        check.command("status");
        std::cout << "Commands: status, reset, arm, zero, left, right, both, stop, quit\n";

        // handle timing
        typedef std::chrono::steady_clock Clock;
        auto previous = Clock::now();
        std::string pending;
        bool discard = false;
        while (!ending && std::cout.good()) {

            // keep reading commands while the pulse timer runs
            pollfd input = {STDIN_FILENO, POLLIN, 0};
            int rc = poll(&input, 1, 5);
            if (rc < 0 && errno != EINTR) throw std::runtime_error("poll_failed");
            if (rc > 0 && (input.revents & (POLLIN | POLLHUP))) {
                char buf[128];
                ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
                if (n == 0) break;
                if (n < 0 && errno != EINTR) throw std::runtime_error("read_failed");

                // reading can be half a line or several whole commands.
                for (ssize_t i = 0; i < n && !ending; ++i) {
                    if (buf[i] == '\n') {
                        if (discard)
                            std::cout << "REJECT: command too long\n";
                        else if (pending == "quit") {
                            check.shutdown();
                            ending = 1;
                        } else
                            check.command(pending);
                        pending.clear();
                        discard = false;
                    } else if (!discard && buf[i] != '\r') {
                        pending += buf[i];
                        if (pending.size() > 64) {
                            pending.clear();
                            discard = true;
                        }
                    }
                }
            }
            auto now = Clock::now();
            double dt = std::chrono::duration<double>(now - previous).count();
            previous = now;
            check.tick(dt);
        }

        // stop motion
        check.shutdown();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
}
