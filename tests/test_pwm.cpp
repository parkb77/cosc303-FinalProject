// Exercise the production sysfs adapter against ordinary files. No real PWM/GPIO.
#include "pwm.hpp"
#include <sys/stat.h>
#include <unistd.h>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

// error handling
void check(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

// write a fake pwm setting
void put(const std::string& p, const std::string& s) {
    std::ofstream f(p);
    f << s;
    check(bool(f), "fixture write");
}

// read a fake pwm setting
std::string get(const std::string& p) {
    std::ifstream f(p);
    std::string s;
    f >> s;
    return s;
}

// temporary files stand in for the kernel pwm controller
struct Fixture {
    std::string root;
    std::vector<std::string> files, dirs;

    Fixture() {
        char name[] = "/tmp/roomba-pwm-test-XXXXXX";
        char* p = mkdtemp(name);
        check(p, "mkdtemp");
        root = p;
        for (const std::string d : {"device", "device/of_node", "pwm0", "pwm1"}) {
            std::string full = root + "/" + d;
            check(mkdir(full.c_str(), 0700) == 0, "fixture mkdir");
            dirs.push_back(full);
        }
        add("lock", "");
        add("npwm", "2");
        add("device/of_node/compatible", "brcm,bcm2835-pwm");
        for (int i = 0; i < 2; ++i)
            for (const std::string field : {"enable", "duty_cycle", "period", "polarity"})
                add("pwm" + std::to_string(i) + "/" + field, field == "polarity" ? "normal" : "0");
    }

    void add(const std::string& p, const std::string& s) {
        files.push_back(root + "/" + p);
        put(files.back(), s);
    }

    ~Fixture() {
        for (auto& f : files)
            unlink(f.c_str());
        for (auto it = dirs.rbegin(); it != dirs.rend(); ++it)
            rmdir(it->c_str());
        rmdir(root.c_str());
    }
};
}

// run pwm setup and cleanup tests without real pins
int main() {
    try {
        Fixture f;
        {
            SysfsPwm pwm(f.root, f.root + "/lock");
            bool failed = false;
            try {
                pwm.set(.4, .45);
            } catch (...) {
                failed = true;
            }
            check(failed, "must initialize before setting duty");
            pwm.initialize();
            check(get(f.root + "/pwm0/period") == "50000", "20 kHz period");
            check(get(f.root + "/pwm1/enable") == "1" && get(f.root + "/pwm1/duty_cycle") == "0",
                  "startup enabled at zero duty");
            pwm.set(.35, .45);
            check(get(f.root + "/pwm0/duty_cycle") == "17500" && get(f.root + "/pwm1/duty_cycle") == "22500",
                  "independent channels");
            failed = false;
            try {
                pwm.set(.2, 1.1);
            } catch (...) {
                failed = true;
            }
            check(failed && get(f.root + "/pwm0/duty_cycle") == "17500",
                  "validate both duties before writes");
            pwm.set(0, 0);
            check(get(f.root + "/pwm0/duty_cycle") == "0", "zero duty on stop");
            failed = false;
            try {
                SysfsPwm second(f.root, f.root + "/lock");
            } catch (...) {
                failed = true;
            }
            check(failed, "exclusive program lock");
        }
        check(get(f.root + "/pwm0/enable") == "0" && get(f.root + "/pwm1/enable") == "0",
              "both disabled on destruction");

        // Refuse to take over a channel already enabled by another owner.
        put(f.root + "/pwm1/enable", "1");
        {
            SysfsPwm pwm(f.root, f.root + "/lock");
            bool failed = false;
            try {
                pwm.initialize();
            } catch (...) {
                failed = true;
            }
            check(failed && get(f.root + "/pwm0/enable") == "0",
                  "preflight both channels before modifying either");
        }
        check(get(f.root + "/pwm1/enable") == "1", "leave foreign channel untouched");
        put(f.root + "/pwm1/enable", "0");

        // Second-channel failure cleans the already-initialized first channel.
        unlink((f.root + "/pwm1/polarity").c_str());
        {
            SysfsPwm pwm(f.root, f.root + "/lock");
            bool failed = false;
            try {
                pwm.initialize();
            } catch (...) {
                failed = true;
            }
            check(failed && get(f.root + "/pwm0/enable") == "0", "partial initialization rolls back");
        }
        put(f.root + "/device/of_node/compatible", "other,pwm");
        bool failed = false;
        try {
            SysfsPwm pwm(f.root, f.root + "/lock");
        } catch (...) {
            failed = true;
        }
        check(failed, "refuse unsupported PWM controller");
        std::cout
            << "PASS: hardware PWM sysfs initialization, duty, validation, ownership, shutdown and rollback.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
