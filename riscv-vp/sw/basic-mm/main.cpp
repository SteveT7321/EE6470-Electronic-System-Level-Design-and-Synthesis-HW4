#include "string"
#include "string.h"
#include "cassert"
#include "stdio.h"
#include "stdlib.h"
#include "stdint.h"

unsigned char header[54] = {
    0x42,          // identity : B
    0x4d,          // identity : M
    0,    0, 0, 0, // file size
    0,    0,       // reserved1
    0,    0,       // reserved2
    54,   0, 0, 0, // RGB data offset
    40,   0, 0, 0, // struct BITMAPINFOHEADER size
    0,    0, 0, 0, // bmp width
    0,    0, 0, 0, // bmp height
    1,    0,       // planes
    24,   0,       // bit per pixel
    0,    0, 0, 0, // compression
    0,    0, 0, 0, // data size
    0,    0, 0, 0, // h resolution
    0,    0, 0, 0, // v resolution
    0,    0, 0, 0, // used colors
    0,    0, 0, 0  // important colors
};

union word {
  int sint;
  unsigned int uint;
  unsigned char uc[4];
};

unsigned int input_rgb_raw_data_offset;
const unsigned int output_rgb_raw_data_offset=54;
int width;
int height;
unsigned int width_bytes;
unsigned short bits_per_pixel;
unsigned short bytes_per_pixel;
unsigned char *source_bitmap;
unsigned char *target_bitmap;




// ---------------------------------------------------------------------------
// Memory-mapped I/O.  On riscv-vp these are plain 32-bit loads and stores.
// With -DHOST_TEST the same program is compiled on the host and the accesses
// are forwarded to the SystemC model of the accelerator (see host_test/).
// ---------------------------------------------------------------------------
#ifdef HOST_TEST
#include "host_mmio.h"
#else
static inline void mmio_write32(uint32_t addr, uint32_t value) {
  *(volatile uint32_t *)addr = value;
}
static inline uint32_t mmio_read32(uint32_t addr) {
  return *(volatile uint32_t *)addr;
}
#endif

#ifndef HOST_TEST
// Newer newlib (xPack riscv-none-elf-gcc 15) links _getentropy_r, which needs a
// _getentropy that riscv-vp's syscall emulation does not provide. Nothing in
// this program uses random numbers.
extern "C" int _getentropy(void *, size_t) { return -1; }
#endif

// MM filter accelerator
static const uint32_t MMFILTER_BASE = 0x73000000;
static const uint32_t MMFILTER_IN_ADDR = MMFILTER_BASE + 0x0;     // pixel(s) in
static const uint32_t MMFILTER_RESULT_ADDR = MMFILTER_BASE + 0x4; // result out

// DMA
static const uint32_t DMA_BASE = 0x70000000;
static const uint32_t DMA_SRC_ADDR = DMA_BASE + 0x0;
static const uint32_t DMA_DST_ADDR = DMA_BASE + 0x4;
static const uint32_t DMA_LEN_ADDR = DMA_BASE + 0x8;
static const uint32_t DMA_OP_ADDR = DMA_BASE + 0xC;
static const uint32_t DMA_OP_MEMCPY = 1;

// true: send the pixels of a window column with one DMA burst
// false: the CPU writes them one word at a time
#ifdef USE_DMA
bool _is_using_dma = true;
#else
bool _is_using_dma = false;
#endif
int read_bmp(std::string infile_name) {
  FILE *fp_s = NULL; // source file handler
  fp_s = fopen(infile_name.c_str(), "rb");
  if (fp_s == NULL) {
    printf("fopen %s error\n", infile_name.c_str());
    return -1;
  }
  // move offset to 10 to find rgb raw data offset
  fseek(fp_s, 10, SEEK_SET);
  if (!fread(&input_rgb_raw_data_offset, sizeof(unsigned int), 1, fp_s)) return -1;

  // move offset to 18 to get width & height;
  fseek(fp_s, 18, SEEK_SET);
  if (!fread(&width, sizeof(unsigned int), 1, fp_s)) return -1;
  if (!fread(&height, sizeof(unsigned int), 1, fp_s)) return -1;

  // get bit per pixel
  fseek(fp_s, 28, SEEK_SET);
  if (!fread(&bits_per_pixel, sizeof(unsigned short), 1, fp_s)) return -1;
  bytes_per_pixel = bits_per_pixel / 8;

  // move offset to input_rgb_raw_data_offset to get RGB raw data
  fseek(fp_s, input_rgb_raw_data_offset, SEEK_SET);

  source_bitmap =
      (unsigned char *)malloc((size_t)width * height * bytes_per_pixel);
  if (source_bitmap == NULL) {
    printf("malloc images_s error\n");
    return -1;
  }

  target_bitmap =
      (unsigned char *)malloc((size_t)width * height * bytes_per_pixel);
  if (target_bitmap == NULL) {
    printf("malloc target_bitmap error\n");
    return -1;
  }

  if (!fread(source_bitmap, sizeof(unsigned char),
             (size_t)(long)width * height * bytes_per_pixel, fp_s))
    return -1;
  fclose(fp_s);

  unsigned int file_size; // file size
  // file size
  file_size = width * height * bytes_per_pixel + output_rgb_raw_data_offset;
  header[2] = (unsigned char)(file_size & 0x000000ff);
  header[3] = (file_size >> 8) & 0x000000ff;
  header[4] = (file_size >> 16) & 0x000000ff;
  header[5] = (file_size >> 24) & 0x000000ff;

  // width
  header[18] = width & 0x000000ff;
  header[19] = (width >> 8) & 0x000000ff;
  header[20] = (width >> 16) & 0x000000ff;
  header[21] = (width >> 24) & 0x000000ff;

  // height
  header[22] = height & 0x000000ff;
  header[23] = (height >> 8) & 0x000000ff;
  header[24] = (height >> 16) & 0x000000ff;
  header[25] = (height >> 24) & 0x000000ff;

  // bit per pixel
  header[28] = bits_per_pixel;

  return 0;
}

int write_bmp(std::string outfile_name) {
  FILE *fp_t = NULL; // target file handler

  fp_t = fopen(outfile_name.c_str(), "wb");
  if (fp_t == NULL) {
    printf("fopen %s error\n", outfile_name.c_str());
    return -1;
  }

  // write header
  fwrite(header, sizeof(unsigned char), output_rgb_raw_data_offset, fp_t);

  // write image
  fwrite(target_bitmap, sizeof(unsigned char),
         (size_t)(long)width * height * bytes_per_pixel, fp_t);

  fclose(fp_t);
  return 0;
}

// Send n pixels (one 32-bit word each) to the accelerator
void write_pixels_to_ACC(const uint32_t *pixels, int n) {
  if (_is_using_dma) {
#ifdef HOST_TEST
    host_dma_memcpy(pixels, MMFILTER_IN_ADDR, n * 4);
#else
    // One DMA burst (n <= 16 words fits the 64-byte DMA buffer).  The DMA is
    // started asynchronously; the following blocking read of the result
    // guarantees that it has finished before the buffer is reused.
    mmio_write32(DMA_SRC_ADDR, (uint32_t)(uintptr_t)pixels);
    mmio_write32(DMA_DST_ADDR, MMFILTER_IN_ADDR);
    mmio_write32(DMA_LEN_ADDR, n * 4);
    mmio_write32(DMA_OP_ADDR, DMA_OP_MEMCPY);
#endif
  } else {
    for (int i = 0; i < n; ++i) mmio_write32(MMFILTER_IN_ADDR, pixels[i]);
  }
}

// Pixel (x, y) of the source image as {R, G, B, flag}, 0 outside the image
uint32_t get_pixel(int x, int y, uint32_t flag) {
  uint32_t r = 0, g = 0, b = 0;
  if (x >= 0 && x < width && y >= 0 && y < height) {
    unsigned char *p = source_bitmap + bytes_per_pixel * (width * y + x);
    r = p[2];
    g = p[1];
    b = p[0];
  }
  return r | (g << 8) | (b << 16) | (flag << 24);
}

#ifdef HOST_TEST
int sw_main(int argc, char *argv[]) {
#else
int main(int argc, char *argv[]) {
#endif
  const char *in_file = (argc > 1) ? argv[1] : "lena_std_short_noise.bmp";
  const char *out_file = (argc > 2) ? argv[2] : "lena_std_noise_out.bmp";
  if (argc > 3) _is_using_dma = (argv[3][0] == '1');

  if (read_bmp(in_file) != 0) return 1;
  printf("======================================\n");
  printf("\t  Reading from array\n");
  printf("======================================\n");
  printf(" input_rgb_raw_data_offset\t= %d\n", input_rgb_raw_data_offset);
  printf(" width\t\t\t\t= %d\n", width);
  printf(" height\t\t\t\t= %d\n", height);
  printf(" bytes_per_pixel\t\t= %d\n", bytes_per_pixel);
  printf(" DMA\t\t\t\t= %s\n", _is_using_dma ? "on" : "off");
  printf("======================================\n");

  const int bound = 2; // the filter needs a 5x5 window
  uint32_t pixels[25];
  printf("Start processing...(%d, %d)\n", width, height);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      int n = 0;
      if (x == 0) {
        // first pixel of a row: the whole 5x5 window, row by row
        for (int v = -bound; v <= bound; ++v)
          for (int u = -bound; u <= bound; ++u) {
            pixels[n] = get_pixel(x + u, y + v, n == 0 ? 1 : 0);
            ++n;
          }
        // send it as 5 bursts of 5 pixels (DMA buffer is 64 bytes)
        for (int k = 0; k < 25; k += 5) write_pixels_to_ACC(pixels + k, 5);
      } else {
        // the accelerator keeps the window: send only the new column
        for (int v = -bound; v <= bound; ++v)
          pixels[n++] = get_pixel(x + bound, y + v, 0);
        write_pixels_to_ACC(pixels, 5);
      }

      word data;
      data.uint = mmio_read32(MMFILTER_RESULT_ADDR);
      unsigned char *q = target_bitmap + bytes_per_pixel * (width * y + x);
      q[2] = data.uc[0];
      q[1] = data.uc[1];
      q[0] = data.uc[2];
    }
  }
  write_bmp(out_file);
  printf("Done, wrote %s\n", out_file);
  return 0;
}
