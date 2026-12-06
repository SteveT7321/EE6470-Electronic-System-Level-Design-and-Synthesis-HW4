#ifndef MM_FILTER_H_
#define MM_FILTER_H_
#include <systemc>
#include <iomanip>
using namespace sc_core;

#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include "filter_def.h"

// Median + mean filter accelerator, memory mapped on the riscv-vp bus.
struct MMFilter : public sc_module {
  tlm_utils::simple_target_socket<MMFilter> tsock;

  sc_fifo<unsigned int> i_pixel;  // {R, G, B, flag}
  sc_fifo<unsigned int> o_result; // {R, G, B, 0}

  // statistics
  unsigned long n_write_trans = 0, n_read_trans = 0, n_pixels_in = 0;

  SC_HAS_PROCESS(MMFilter);

  // latency: cycles to process one window column (shift, 5 new pixels,
  // 3 new medians, mean). A new 5x5 window is 5 columns: 5 * latency.
  unsigned latency;

  MMFilter(sc_module_name n, unsigned latency = FILTER_LATENCY)
      : sc_module(n), tsock("t_skt"), i_pixel("i_pixel", WIN * WIN),
        o_result("o_result", 4), latency(latency) {
    tsock.register_b_transport(this, &MMFilter::blocking_transport);
    SC_THREAD(do_filter);
  }

  ~MMFilter() {
    std::cout << name() << ": " << n_write_trans << " write transactions ("
              << n_pixels_in << " pixels), " << n_read_trans
              << " read transactions" << std::endl;
  }

  void do_filter() {
    // Data buffers kept between two output pixels of the same row
    unsigned char win[3][WIN][WIN] = {};       // 5x5 window [ch][row][col]
    unsigned char med[3][MASK_Y][MASK_X] = {}; // 3x3 medians [ch][row][col]
    word w;
    unsigned columns; // window columns processed for this output
    auto store = [&](int v, int u) {
      win[0][v][u] = w.uc[0];
      win[1][v][u] = w.uc[1];
      win[2][v][u] = w.uc[2];
    };

    while (true) {
      w.uint = i_pixel.read();
      if (w.uc[3]) {
        columns = WIN;
        // new window: 25 pixels, 9 medians
        for (int v = 0; v < WIN; ++v)
          for (int u = 0; u < WIN; ++u) {
            if (v || u) w.uint = i_pixel.read();
            store(v, u);
          }
        for (int c = 0; c < 3; ++c)
          for (int v = 0; v < MASK_Y; ++v)
            for (int u = 0; u < MASK_X; ++u)
              med[c][v][u] = median3x3(win[c], v, u);
      } else {
        columns = 1;
        // window moved right: shift buffers, 5 new pixels, 3 new medians
        for (int c = 0; c < 3; ++c) {
          for (int v = 0; v < WIN; ++v)
            for (int u = 0; u < WIN - 1; ++u)
              win[c][v][u] = win[c][v][u + 1];
          for (int v = 0; v < MASK_Y; ++v)
            for (int u = 0; u < MASK_X - 1; ++u)
              med[c][v][u] = med[c][v][u + 1];
        }
        for (int v = 0; v < WIN; ++v) {
          if (v) w.uint = i_pixel.read();
          store(v, WIN - 1);
        }
        for (int c = 0; c < 3; ++c)
          for (int v = 0; v < MASK_Y; ++v)
            med[c][v][MASK_X - 1] = median3x3(win[c], v, MASK_X - 1);
      }

      word result;
      result.uc[0] = mean3x3(med[0]);
      result.uc[1] = mean3x3(med[1]);
      result.uc[2] = mean3x3(med[2]);
      result.uc[3] = 0;
      wait(columns * latency * CLOCK_PERIOD, SC_NS); // computation time
      o_result.write(result.uint);
    }
  }

  void blocking_transport(tlm::tlm_generic_payload &payload,
                          sc_core::sc_time &delay) {
    // The initiator's local time offset (delay) is left untouched: upstream
    // riscv-vp asserts that a target never decreases it. With the default
    // 10 ns TLM quantum this is at most one cycle off when a FIFO blocks.
    sc_dt::uint64 addr = payload.get_address();
    unsigned char *data_ptr = payload.get_data_ptr();
    unsigned int len = payload.get_data_length();
    word w;

    switch (payload.get_command()) {
    case tlm::TLM_READ_COMMAND:
      ++n_read_trans;
      if (addr != MM_FILTER_RESULT_ADDR || len != 4) {
        std::cerr << "READ Error! MMFilter: address 0x" << std::hex << addr
                  << std::dec << " (length " << len << ") is not valid"
                  << std::endl;
        payload.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return;
      }
      w.uint = o_result.read(); // blocks until the filter has a result
      for (int i = 0; i < 4; ++i) data_ptr[i] = w.uc[i];
      break;

    case tlm::TLM_WRITE_COMMAND:
      ++n_write_trans;
      if (addr != MM_FILTER_R_ADDR || len == 0 || len % 4 != 0) {
        std::cerr << "WRITE Error! MMFilter: address 0x" << std::hex << addr
                  << std::dec << " (length " << len << ") is not valid"
                  << std::endl;
        payload.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return;
      }
      for (unsigned int k = 0; k < len; k += 4) { // one pixel per 4 bytes
        for (int i = 0; i < 4; ++i) w.uc[i] = data_ptr[k + i];
        i_pixel.write(w.uint);
        ++n_pixels_in;
      }
      break;

    default:
      payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
      return;
    }
    payload.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};
#endif
