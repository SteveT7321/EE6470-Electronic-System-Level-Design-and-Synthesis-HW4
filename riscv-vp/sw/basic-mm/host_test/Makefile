# Runs ../main.cpp on the host against the SystemC accelerator model.
# Needs only SystemC (no RISC-V tool chain, no riscv-vp).
SYSTEMC_HOME ?= $(HOME)/usr/local/systemc-2.3.4
SYSTEMC_LIB  ?= lib-linux64
VP_ACC        = ../../../vp/src/platform/basic-acc

CXXFLAGS = -std=c++17 -O2 -DHOST_TEST -I. -I$(VP_ACC) -I$(SYSTEMC_HOME)/include
LDFLAGS  = -L$(SYSTEMC_HOME)/$(SYSTEMC_LIB) -Wl,-rpath,$(SYSTEMC_HOME)/$(SYSTEMC_LIB) -lsystemc -lpthread

host_test: host_main.cpp ../main.cpp host_mmio.h $(VP_ACC)/MMFilter.h $(VP_ACC)/filter_def.h
	$(CXX) $(CXXFLAGS) host_main.cpp ../main.cpp -o $@ $(LDFLAGS)

# DMA off and on; both outputs are compared with the golden image
check: host_test
	./host_test ../lena_std_short_noise.bmp out_cpu.bmp 0
	./host_test ../lena_std_short_noise.bmp out_dma.bmp 1
	diff -s out_cpu.bmp ../../../../golden/lena_std_short_noise_golden.bmp
	diff -s out_dma.bmp ../../../../golden/lena_std_short_noise_golden.bmp

clean:
	rm -f host_test out_cpu.bmp out_dma.bmp
