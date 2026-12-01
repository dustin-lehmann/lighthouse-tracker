# Host regression test for the Lighthouse V1 decode chain (no hardware needed).
#   make -C firmware/host_test        build + run
SRC_DIR := ../tracker_stm32/firmware
SRCS    := lighthouse_decode_test.cpp \
           $(SRC_DIR)/tracking/lighthouse_sensor.cpp \
           $(SRC_DIR)/tracking/ootx_decoder.cpp \
           $(SRC_DIR)/tracking/base_station.cpp \
           $(SRC_DIR)/tracking/base_tracker.cpp \
           $(SRC_DIR)/tracking/sweep_assembler.cpp
CXXFLAGS ?= -std=gnu++14 -O2 -Wall -Wextra

run: lighthouse_decode_test
	./lighthouse_decode_test

lighthouse_decode_test: $(SRCS) $(wildcard $(SRC_DIR)/tracking/*.h)
	$(CXX) $(CXXFLAGS) -I $(SRC_DIR) $(SRCS) -o $@ -lm

clean:
	rm -f lighthouse_decode_test

.PHONY: run clean
