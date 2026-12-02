CXX = g++
CXXFLAGS = -std=c++11 -Wall -Wextra -Wpedantic -O2
CPPFLAGS = -Icpp/include
SOURCES = cpp/src/main.cpp cpp/src/motion.cpp

.PHONY: all test demo gui clean
all: build/motion_api

build/motion_api: $(SOURCES) cpp/include/motion.hpp
        mkdir -p build
        $(CXX) $(CPPFLAGS) $(CXXFLAGS) $(SOURCES) -o $@

test: all
        python3 -m unittest discover -s tests -v

demo: all
        python3 python/demo.py

gui: all
        python3 python/WebGUI.py

clean:
        rm -rf build
