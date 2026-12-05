# DMA=1 sends every window column to the accelerator with one DMA burst
DMA ?= 0
ifeq ($(DMA), 1)
DMA_FLAG = -DUSE_DMA
endif

all : main.cpp
	riscv32-unknown-elf-g++ -std=c++14 -O2 $(DMA_FLAG) main.cpp -o main -march=rv32ima -mabi=ilp32

sim: all
	$(EE6470)/riscv-vp/vp/build/bin/riscv-vp-acc --intercept-syscalls main

clean:
	rm -f main lena_std_noise_out.bmp
