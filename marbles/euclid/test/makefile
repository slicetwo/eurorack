# PC tests for the Euclidean engine.
# Run from the repository root:  make -f marbles/euclid/test/makefile
# Needs only g++ (the one already installed for building firmware is not used:
# this builds for your PC).

CXX      ?= g++
CXXFLAGS = -std=c++11 -O2 -Wall -Wextra -Werror -I.
# The engine files are also compiled with the same restrictions the module's
# build uses (no exceptions, no run-time type information).
ENGINE_FLAGS = -fno-exceptions -fno-rtti

BUILD = build/euclid_test
HEADERS = $(wildcard marbles/euclid/*.h)

all: $(BUILD)/euclid_test $(BUILD)/clock_test
	./$(BUILD)/euclid_test
	./$(BUILD)/clock_test

$(BUILD)/euclid_pattern.o: marbles/euclid/euclid_pattern.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(ENGINE_FLAGS) -c $< -o $@

$(BUILD)/euclid_test.o: marbles/euclid/test/euclid_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/euclid_test: $(BUILD)/euclid_pattern.o $(BUILD)/euclid_test.o
	$(CXX) $^ -o $@

$(BUILD)/clock_test.o: marbles/euclid/test/clock_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/clock_test: $(BUILD)/clock_test.o
	$(CXX) $^ -o $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean
