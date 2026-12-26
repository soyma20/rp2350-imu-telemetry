CXX ?= clang++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -Wshadow -Wconversion \
            -fno-exceptions -fno-rtti -Icore/include

BUILD_DIR := build_host

.PHONY: all test clean

all: test

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/test_core_step1: tests/test_core_step1.cpp core/include/imu_types.hpp core/include/complementary_filter.hpp core/include/health_fsm.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $< -o $@

$(BUILD_DIR)/test_core_step2: tests/test_core_step2.cpp core/include/imu_types.hpp core/include/telemetry_protocol.hpp core/include/horizon_renderer.hpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $< -o $@

test: $(BUILD_DIR)/test_core_step1 $(BUILD_DIR)/test_core_step2
	./$(BUILD_DIR)/test_core_step1
	./$(BUILD_DIR)/test_core_step2

clean:
	rm -rf $(BUILD_DIR)
