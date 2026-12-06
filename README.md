# 2023 EE6470 HW4 — Median and Mean Filter Accelerator on riscv-vp

把 median + mean filter 做成 memory-mapped 加速器 `MMFilter`，掛在 riscv-vp 的 basic 平台（位址 `0x73000000`），再由 RISC-V 軟體 `sw/basic-mm/main.cpp` 讀圖、把像素送進加速器、取回結果、寫出圖片。

平台建在上游 riscv-vp（agra-uni-bremen/riscv-vp，commit `48b2f58`，和 Final-FFT 同一版）上。本 repo 只放自己的檔案，`setup.sh` 把平台目錄連結進 riscv-vp 再編譯；其他周邊（DMA、terminal…）直接用上游 basic 平台的。

```
setup.sh                                          建置 riscv-vp-acc
riscv-vp/vp/src/platform/basic-acc/MMFilter.h     加速器（TLM target）
riscv-vp/vp/src/platform/basic-acc/filter_def.h   暫存器位址、latency、median/mean 函式
riscv-vp/vp/src/platform/basic-acc/main.cpp       平台：上游 basic 平台＋MMFilter（改動處標 "HW4"）
riscv-vp/sw/basic-mm/main.cpp                     RISC-V 軟體
riscv-vp/sw/basic-mm/host_test/                   不用 RISC-V 工具鏈的主機測試
```

## 結果圖

RISC-V 程式在 riscv-vp 上把像素送進加速器、再取回結果組成的圖（`make check`，DMA 關；DMA 開的輸出完全相同），與 `reference/mm_reference.py` 逐位元一致。左：輸入（有椒鹽雜訊）；右：輸出；下排是紅框放大。白點被 median 去掉，mean 讓畫面稍微平滑；邊緣一圈略暗是因為影像外補 0（題目定義，參考模型也一樣）。

![lena](images/lena.png)

## 加速器

演算法同 HW1～HW3：每個通道先做 3×3 median，再對 3×3 個 median 做加權平均（`[[1,1,1],[1,2,1],[1,1,1]]`／10），影像外補 0，一個輸出依賴 5×5 視窗。加速器內部保留視窗：每列第一個像素收 25 個像素，其餘只收新的一行 5 個像素。

| Offset | 方向 | 內容 |
|---|---|---|
| `0x0` | write | 一或多個像素，每個 4 bytes `{R, G, B, flag}`。flag = 1 表示新的 5×5 視窗，flag = 0 表示新的一行。一筆交易可以帶多個像素（DMA burst） |
| `0x4` | read | 下一個結果 `{R, G, B, 0}`；還沒算完時會等到算完 |

運算延遲以「視窗的一行」為單位：每處理一行要 `FILTER_LATENCY` cycles，新視窗是 5 行（5 × latency），之後每個輸出 1 行。預設 37 cycles，來自 HW3 用 Bambu 合成的 UNROLL_4P 設定（RTL 協同模擬量到：無輸出 35、有輸出 37 cycles，見 HW3 README）；新視窗用 5 × 37 = 185，比實際的 4 × 35 + 37 = 177 多 8 cycles。執行時可用 `--filter-latency N` 改。

## 軟體

- 一律用 32-bit `volatile` load/store 存取加速器，確保每次是一筆 4-byte 交易。
- `make` 用 CPU 逐字寫入；`make DMA=1` 改成每 5 個像素（20 bytes）一次 DMA burst（DMA buffer 64 bytes）。DMA 是非同步的，而且不會更新狀態暫存器，所以軟體在每次 DMA 後都用阻塞讀取取回結果：能讀到結果，代表這次 DMA 已經做完，buffer 可以重用。

> 修正說明：舊版無法建置——平台 `main.cpp` 綁到不存在的 `sobel_filter`；`MMFilter.h` 把一維陣列當二維用，還引用了未定義的 `SOBEL_FILTER_RESULT_ADDR`。軟體的 x、y 索引互換，`fread` 讀 2 bytes 進 1 byte 的 `bits_per_pixel`，`fread` 被包在 `assert()` 裡（定義 `NDEBUG` 就不會讀檔），而且 mean filter 沒有作用。

## 執行（riscv-vp）

需要的套件和 xPack `riscv-none-elf-gcc` 與 Final-FFT 相同（見 `Final-FFT/part2-riscv-vp/setup.sh`）。

```
$ ./setup.sh                       # clone riscv-vp 到 ./riscv-vp-upstream 並編譯
$ # 或沿用 Final-FFT 已編好的：RISCV_VP=<Final-FFT>/part2-riscv-vp/riscv-vp ./setup.sh
$ cd riscv-vp/sw/basic-mm
$ make check                       # 不用 DMA；VP_BIN=<riscv-vp>/vp/build/bin 可指定 VP 位置
$ make check DMA=1
```

輸出在 `build-dma0/`、`build-dma1/` 的 `lena_std_noise_out.bmp`，`make check` 會用 `reference/mm_reference.py` 逐位元比對。

移植到上游 riscv-vp 時遇到三個問題，都只在本 repo 的檔案裡處理：

- 上游的 `ELFLoader::get_heap_addr()` 取 ELF 的**最後一個** program header 當記憶體結尾；新版 binutils 把空的 `GNU_STACK` 放在最後，heap 會從位址 0 開始，`malloc` 的影像 buffer 蓋掉程式碼。平台 `main.cpp` 改用 `_end` 符號決定 heap 起點。
- 上游的 ISS 不允許 target 把交易的 delay 調小（`assert(local_delay >= ...)`），所以 `MMFilter` 不再 `wait(delay); delay = 0`。TLM quantum 預設 10 ns，FIFO 阻塞時最多差 1 cycle。
- xPack GCC 15 的 newlib 需要 `_getentropy`，`main.cpp` 補一個空的實作（程式不用亂數）。

## 主機測試（不需 RISC-V 工具鏈）

`host_test/` 把同一份 `main.cpp` 以 `-DHOST_TEST` 編譯成主機程式，對加速器的存取轉成 TLM 交易，送到同一份 `MMFilter.h` SystemC 模型：

```
$ cd riscv-vp/sw/basic-mm/host_test
$ make check SYSTEMC_HOME=/path/to/systemc
```

## 驗證狀態與結果

| 項目 | 狀態 |
|---|---|
| 主機測試，DMA 關／開 | **已實跑**（SystemC 2.3.4；2026-12-06 在 Ubuntu 用 SystemC 2.3.3 重跑）：兩種模式輸出都與 golden 相同 |
| riscv-vp `make check`，DMA 關／開 | **已實跑**（Ubuntu 20.04，xPack GCC 15.2，riscv-vp `48b2f58`）：兩種模式輸出都與 `mm_reference.py` 逐位元相同 |

riscv-vp 模擬時間（256×256，實跑；包含 RISC-V 讀檔、算像素位址、寫檔，不只是加速器時間）：

| `--filter-latency` | 來源 | CPU 逐字寫入 | DMA burst |
|---|---|---|---|
| 37（預設） | Bambu UNROLL_4P | 513.29 ms | 496.61 ms |
| 71 | Bambu UNROLL | 535.92 ms | 519.24 ms |
| 942 | Bambu BASE | 1,115.66 ms | 1,098.98 ms |

加速器每張圖要處理 256 × (5 + 255) = 66,560 行；latency 從 37 增加到 71，模擬時間多約 22.6 ms，接近 66,560 × 34 × 10 ns = 22.6 ms，表示加速器運算和 CPU 是串行的（軟體每送一行就阻塞讀結果）。DMA 在三種 latency 下都省約 16.7 ms。

主機測試的交易數（256×256，實跑）：

| 模式 | CPU 發出的交易 | 加速器寫交易 | 加速器讀交易 | 傳入像素 |
|---|---|---|---|---|
| CPU 逐字寫入 | 398,336 | 332,800 | 65,536 | 332,800 |
| DMA burst | 132,096（含 DMA 暫存器設定） | 66,560 | 65,536 | 332,800 |

傳入像素 = 256 × (25 + 255 × 5) = 332,800。主機測試的 simulated time（27.96 ms／25.29 ms，latency 37）只用「每次存取 1 個 bus cycle」的簡化模型，**不是 riscv-vp 的時間**，指令執行時間要在 riscv-vp 上量。DMA 在 riscv-vp 上的好處，是把每 5 次 CPU store 換成 4 次 DMA 暫存器寫入加一次 burst；實際省多少要看 riscv-vp 的 bus 與 DMA 時序。
