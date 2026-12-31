SHELL := /bin/bash
.SHELLFLAGS := -o pipefail -c

# Makefile for Vitis accelerated kernel linking

PLATFORM      := xilinx_u50_gen3x16_xdma_5_202210_1
XO_FILES      := ./map_hw.xo
XCLBIN_NAME   := map_hw_kernel
CONFIG_FILE   := ./link.cfg
TARGET        ?= hw
ENABLE_PROFILING ?= 0
KERNEL_FREQ   ?= 300

BUILD_DIR     := ./build_temp
REPORT_DIR    := ./report
OUTPUT_DIR    := ./output
VPP           := v++
XCLBIN        := $(OUTPUT_DIR)/$(XCLBIN_NAME).xclbin

.PHONY: all xclbin check-env clean help

all: xclbin

xclbin: $(XCLBIN)

$(XCLBIN): $(XO_FILES) $(CONFIG_FILE)
	mkdir -p $(BUILD_DIR) $(REPORT_DIR) $(OUTPUT_DIR)
	$(VPP) -l -t $(TARGET) \
		--platform $(PLATFORM) \
		--kernel_frequency $(KERNEL_FREQ) \
		--temp_dir $(BUILD_DIR) \
		--report_dir $(REPORT_DIR) \
		--config $(CONFIG_FILE) \
		--remote_ip_cache $(CURDIR)/.ipcache \
		--save-temps \
		-o $@ \
		$(XO_FILES) 2>&1 | tee $(BUILD_DIR)/link.log
	@echo "XCLBIN generated: $@"

check-env:
	@which $(VPP) || (echo "Vitis environment not configured!"; exit 1)

clean:
	rm -rf $(BUILD_DIR) $(REPORT_DIR) $(OUTPUT_DIR)
	@echo "Cleaned build artifacts"

help:
	@echo "Usage:"
	@echo "  make [TARGET=<hw|hw_emu|sw_emu>]"
	@echo "Examples:"
	@echo "  make TARGET=hw_emu"
	@echo "  make TARGET=sw_emu"
