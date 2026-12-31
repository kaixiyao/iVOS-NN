SHELL := /bin/bash
.SHELLFLAGS := -o pipefail -c
CXX := g++
SRC := ../src
BUILD_DIR := build_temp
INCLUDES := -I$(SRC) -I/opt/xilinx/xrt/include -I/tools/Xilinx/Vitis/2024.2/include
CXXFLAGS := -std=c++17 -O0 -Wno-unknown-pragmas -Wno-narrowing
TARGET := $(BUILD_DIR)/host.exe
.PHONY: all
all: $(TARGET)
$(BUILD_DIR):
	mkdir -p $@
$(BUILD_DIR)/map_cpu.o: $(SRC)/map_cpu.cpp $(SRC)/map_cpu.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $< -o $@
$(TARGET): $(SRC)/host.cpp $(BUILD_DIR)/map_cpu.o
	$(CXX) $(CXXFLAGS) $(INCLUDES) $^ -L/opt/xilinx/xrt/lib -lxrt_coreutil -lpthread -o $@
