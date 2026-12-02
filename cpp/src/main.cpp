// stdin is the command pipe from Python. stdout is ONLY for JSON replies.
#include "motion.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t stopping = 0;
void signal_stop(int) { stopping = 1; }
}



int main(int argc, char** argv) {
    
    // 
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, signal_stop);
    std::signal(SIGTERM, signal_stop);
    // ingest argv and config
    try {
        std::string config = "config/mock.conf";

        for (int i=1; i<argc; ++i) {
            std::string arg = argv[i];
            if (arg == "--config" && i+1 < argc) {
                config = argv[++i];
            } else if (arg == "--backend" && i+1 < argc) {
                if (std::string(argv[++i]) != "mock")
                    throw std::runtime_error("only_mock_backend_available");
            } else {
                throw std::runtime_error("usage: motion_api [--backend mock] [--config config/mock.conf]");
            }
        }
	//
	// load configurations
        Motion motion(Config::load(config), [](const std::string& reply) {
            std::cout << reply << std::endl;   // flush so python sees it right away
        });
	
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
	    if (result < 0 && errno != EINTR)
                throw std::runtime_error("poll_failed");
            if (result > 0 && (input.revents & (POLLERR | POLLNVAL)))
                throw std::runtime_error("input_pipe_failed");
	    
	    // read actual input 
            if (result > 0 && (input.revents & (POLLIN | POLLHUP))) {
                char buffer[1024];
                ssize_t n = read(STDIN_FILENO, buffer, sizeof buffer);
                if (n == 0) {
                    motion.shutdown();
                    return 0;
                }
                if (n < 0 && errno != EINTR)
                    throw std::runtime_error("read_failed");

                // reading can be half a line or several whole commands.
                for (ssize_t i=0; i<n; ++i) {
                    if (buffer[i] == '\n') {
                        motion.command(discard ? "0" : pending);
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

            // small steps make the simulated pose less jumpy.
            // after a really long pause let the timeout handle the move
            if (dt > 1) motion.tick(dt);
            else while (dt > 0) {
                double step = std::min(dt, .01);
                motion.tick(step);
                dt -= step;
            }
        }
	
	// stop motion
        motion.shutdown();
        return stopping ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
