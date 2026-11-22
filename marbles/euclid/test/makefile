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

all: $(BUILD)/euclid_test $(BUILD)/clock_test $(BUILD)/control_test $(BUILD)/shuffle_tap_test $(BUILD)/x_modes_test $(BUILD)/led_test $(BUILD)/fill_test $(BUILD)/probe_test $(BUILD)/settings_test $(BUILD)/reset_test check_no_libm
	./$(BUILD)/euclid_test
	./$(BUILD)/clock_test
	./$(BUILD)/control_test
	./$(BUILD)/shuffle_tap_test
	./$(BUILD)/x_modes_test
	./$(BUILD)/led_test
	./$(BUILD)/fill_test
	./$(BUILD)/probe_test
	./$(BUILD)/settings_test
	./$(BUILD)/reset_test

# The module's firmware is linked without the standard math library (its
# linker script discards it), so engine code must not call powf, floorf and so
# on. This compiles the engine code and fails if any such call appears.
check_no_libm: marbles/euclid/test/libm_check.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(ENGINE_FLAGS) -c marbles/euclid/test/libm_check.cc -o $(BUILD)/libm_check.o
	@if nm -u $(BUILD)/libm_check.o | grep -E 'powf|expf|logf|log2f|sqrtf|floorf|ceilf|roundf|fmodf|sinf|cosf|tanf|exp2f|pow$$|floor$$|ceil$$|exp$$|log$$|sqrt$$'; then echo "FAIL: engine code calls the math library"; exit 1; else echo "no math library calls in engine code: OK"; fi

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

$(BUILD)/control_test.o: marbles/euclid/test/control_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/control_test: $(BUILD)/euclid_pattern.o $(BUILD)/control_test.o
	$(CXX) $^ -o $@

$(BUILD)/shuffle_tap_test.o: marbles/euclid/test/shuffle_tap_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/shuffle_tap_test: $(BUILD)/euclid_pattern.o $(BUILD)/shuffle_tap_test.o
	$(CXX) $^ -o $@

$(BUILD)/x_modes_test.o: marbles/euclid/test/x_modes_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/x_modes_test: $(BUILD)/euclid_pattern.o $(BUILD)/x_modes_test.o
	$(CXX) $^ -o $@

$(BUILD)/led_test.o: marbles/euclid/test/led_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/led_test: $(BUILD)/euclid_pattern.o $(BUILD)/led_test.o
	$(CXX) $^ -o $@

$(BUILD)/fill_test.o: marbles/euclid/test/fill_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/fill_test: $(BUILD)/euclid_pattern.o $(BUILD)/fill_test.o
	$(CXX) $^ -o $@

$(BUILD)/probe_test.o: marbles/euclid/test/probe_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/probe_test: $(BUILD)/probe_test.o
	$(CXX) $^ -o $@

$(BUILD)/settings_test.o: marbles/euclid/test/settings_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/settings_test: $(BUILD)/euclid_pattern.o $(BUILD)/settings_test.o
	$(CXX) $^ -o $@

$(BUILD)/reset_test.o: marbles/euclid/test/reset_test.cc $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/reset_test: $(BUILD)/euclid_pattern.o $(BUILD)/reset_test.o
	$(CXX) $^ -o $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean check_no_libm
