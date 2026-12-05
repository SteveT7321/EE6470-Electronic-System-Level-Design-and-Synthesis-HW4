// Host test bench for HW4: runs the RISC-V software (../main.cpp, compiled
// with -DHOST_TEST) on the host and connects its memory-mapped accesses to the
// SystemC model of the accelerator (vp/src/platform/basic-acc/MMFilter.h).
// This checks the software driver and the accelerator model together without
// the RISC-V tool chain; it does not model the CPU timing.
#include <cstdlib>
#include <iostream>
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "MMFilter.h"
#include "host_mmio.h"

int sw_main(int argc, char *argv[]);

static const uint32_t MMFILTER_BASE = 0x73000000;
static const uint32_t MMFILTER_SIZE = 0x01000000;

struct HostCPU : public sc_module {
  tlm_utils::simple_initiator_socket<HostCPU> isock;
  int argc;
  char **argv;
  int exit_code = -1;
  unsigned long n_trans = 0;

  SC_HAS_PROCESS(HostCPU);
  HostCPU(sc_module_name n, int argc, char **argv)
      : sc_module(n), isock("isock"), argc(argc), argv(argv) {
    SC_THREAD(run);
  }

  void run() {
    exit_code = sw_main(argc, argv);
    sc_stop();
  }

  void transport(tlm::tlm_command cmd, uint32_t addr, unsigned char *data,
                 unsigned int len) {
    if (addr < MMFILTER_BASE || addr >= MMFILTER_BASE + MMFILTER_SIZE) {
      std::cerr << "HostCPU: access to unmapped address 0x" << std::hex << addr
                << std::endl;
      std::exit(1);
    }
    tlm::tlm_generic_payload trans;
    trans.set_command(cmd);
    trans.set_address(addr - MMFILTER_BASE);
    trans.set_data_ptr(data);
    trans.set_data_length(len);
    trans.set_streaming_width(len);
    trans.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
    sc_time delay = SC_ZERO_TIME;
    isock->b_transport(trans, delay);
    if (!trans.is_response_ok()) {
      std::cerr << "HostCPU: transaction failed at 0x" << std::hex << addr
                << std::endl;
      std::exit(1);
    }
    ++n_trans;
    wait(delay + sc_time(CLOCK_PERIOD, SC_NS)); // one bus cycle per access
  }
};

static HostCPU *cpu = nullptr;

void mmio_write32(uint32_t addr, uint32_t value) {
  cpu->transport(tlm::TLM_WRITE_COMMAND, addr, (unsigned char *)&value, 4);
}

uint32_t mmio_read32(uint32_t addr) {
  uint32_t value = 0;
  cpu->transport(tlm::TLM_READ_COMMAND, addr, (unsigned char *)&value, 4);
  return value;
}

void host_dma_memcpy(const void *src, uint32_t dst, uint32_t len) {
  cpu->transport(tlm::TLM_WRITE_COMMAND, dst, (unsigned char *)src, len);
}

int sc_main(int argc, char **argv) {
  HostCPU host("host", argc, argv);
  MMFilter filter("mm_filter");
  host.isock.bind(filter.tsock);
  cpu = &host;
  sc_start();
  std::cout << "Simulated time == " << sc_time_stamp() << std::endl;
  std::cout << "Bus transactions issued by the CPU == " << host.n_trans
            << std::endl;
  return host.exit_code;
}
