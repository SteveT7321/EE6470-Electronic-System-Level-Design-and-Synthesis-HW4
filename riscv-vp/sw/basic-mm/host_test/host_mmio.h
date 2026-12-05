// Host-side replacements for the memory-mapped I/O of main.cpp.
// Only used when main.cpp is compiled with -DHOST_TEST (see host_main.cpp).
#ifndef HOST_MMIO_H_
#define HOST_MMIO_H_
#include <stdint.h>

void mmio_write32(uint32_t addr, uint32_t value);
uint32_t mmio_read32(uint32_t addr);
// one DMA burst of len bytes from src to the bus address dst
void host_dma_memcpy(const void *src, uint32_t dst, uint32_t len);

#endif
