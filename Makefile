CXX = g++
CXXFLAGS = -std=c++11 -Wall -Wextra -Wpedantic -O2
CPPFLAGS = -Icpp/include
SOURCES = cpp/src/main.cpp cpp/src/motion.cpp cpp/src/gpio_backend.cpp cpp/src/pwm.cpp
.PHONY: all test demo clean gui
all: build/motion_api
build/motion_api: $(SOURCES) cpp/include/motion.hpp cpp/include/gpio_backend.hpp cpp/include/pwm.hpp
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(SOURCES) -o $@
build/test_gpio: cpp/bench/driver_check.cpp cpp/include/driver_check.hpp tests/test_gpio.cpp cpp/src/gpio_backend.cpp cpp/src/pwm.cpp cpp/src/motion.cpp cpp/include/gpio_backend.hpp cpp/include/pwm.hpp cpp/include/motion.hpp
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) tests/test_gpio.cpp cpp/src/gpio_backend.cpp cpp/src/pwm.cpp cpp/src/motion.cpp cpp/bench/driver_check.cpp -Wl,--wrap=ioctl -o $@

build/test_pwm: tests/test_pwm.cpp cpp/src/pwm.cpp cpp/include/pwm.hpp
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) tests/test_pwm.cpp cpp/src/pwm.cpp -o $@

test: all build/driver_check build/test_gpio build/test_pwm
	./build/test_gpio
	./build/test_pwm
	python3 -m unittest discover -s tests -v
demo: all
	python3 python/demo.py
clean:
	rm -f build/motion_api build/driver_check build/test_gpio build/test_pwm

gui: all
	python3 python/WebGUI.py

.PHONY: driver-check
driver-check: build/driver_check
build/driver_check: cpp/bench/main.cpp cpp/bench/driver_check.cpp cpp/include/driver_check.hpp cpp/src/gpio_backend.cpp cpp/src/pwm.cpp cpp/include/gpio_backend.hpp cpp/include/pwm.hpp
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) cpp/bench/main.cpp cpp/bench/driver_check.cpp cpp/src/gpio_backend.cpp cpp/src/pwm.cpp -o $@
