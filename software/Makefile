# Host builds (Linux/macOS): the simulator library and the scenario tests.  Firmware builds with PlatformIO (firmware/*).
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall
all: sim test
sim: sim/libdomesim.so
sim/libdomesim.so: core/dome_core.cpp core/dome_core.h sim/domesim.cpp
	$(CXX) $(CXXFLAGS) -shared -fPIC -o $@ core/dome_core.cpp sim/domesim.cpp
tests/test_scenarios: core/dome_core.cpp core/dome_core.h sim/domesim.cpp tests/test_scenarios.cpp
	$(CXX) $(CXXFLAGS) -o $@ core/dome_core.cpp tests/test_scenarios.cpp
test: tests/test_scenarios
	./tests/test_scenarios
run: sim
	python3 sim/server.py
clean:
	rm -f sim/libdomesim.so tests/test_scenarios
.PHONY: all sim test run clean
