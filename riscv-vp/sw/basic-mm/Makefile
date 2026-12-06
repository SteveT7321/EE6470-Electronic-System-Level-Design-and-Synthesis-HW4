# RISC-V software for the HW4 platform (riscv-vp-acc, see ../../../setup.sh).
#   make sim   [DMA=1]   build and run on riscv-vp
#   make check [DMA=1]   ... and compare the output with reference/mm_reference.py
# DMA=1 sends every window column to the accelerator with one DMA burst.
DMA ?= 0
RISCV_PREFIX ?= riscv-none-elf-
VP_BIN ?= ../../../riscv-vp-upstream/vp/build/bin
VP_FLAGS ?= --intercept-syscalls --error-on-zero-traphandler=true --quiet
PYTHON ?= python3
IN = lena_std_short_noise.bmp
OUT = lena_std_noise_out.bmp

ifeq ($(DMA), 1)
DMA_FLAG = -DUSE_DMA
endif
BUILD = build-dma$(DMA)

$(BUILD)/main: main.cpp
	mkdir -p $(BUILD)
	$(RISCV_PREFIX)g++ -std=c++14 -O2 -Wall $(DMA_FLAG) main.cpp -o $@ -march=rv32ima_zicsr -mabi=ilp32

sim: $(BUILD)/main
	cp $(IN) $(BUILD)/
	cd $(BUILD) && $(abspath $(VP_BIN))/riscv-vp-acc $(VP_FLAGS) main $(EXTRA_ARGS) | tee sim.log

check: sim
	$(PYTHON) ../../../reference/mm_reference.py check $(IN) $(BUILD)/$(OUT)

clean:
	rm -rf build-*

.PHONY: sim check clean
