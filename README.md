# 2023 EE6470 HW4 — Median and Mean Filter Accelerator on riscv-vp

把 median + mean filter 做成 memory-mapped 加速器 `MMFilter`，掛在課程 riscv-vp 的 `basic-acc` 平台（位址 `0x73000000`），再由 RISC-V 軟體 `sw/basic-mm/main.cpp` 讀圖、把像素送進加速器、取回結果、寫出圖片。

本 repo 只放修改過的檔案，要疊到課程提供的 riscv-vp 原始碼上：

```
riscv-vp/vp/src/platform/basic-acc/MMFilter.h     加速器（TLM target）
riscv-vp/vp/src/platform/basic-acc/filter_def.h   暫存器位址、median/mean 函式
riscv-vp/vp/src/platform/basic-acc/main.cpp       平台：把 MMFilter 接到 bus port 12
riscv-vp/sw/basic-mm/main.cpp                     RISC-V 軟體
riscv-vp/sw/basic-mm/host_test/                   不用 RISC-V 工具鏈的主機測試
```

## 加速器

演算法同 HW1～HW3：每個通道先做 3×3 median，再對 3×3 個 median 做加權平均（`[[1,1,1],[1,2,1],[1,1,1]]`／10），影像外補 0，一個輸出依賴 5×5 視窗。加速器內部保留視窗：每列第一個像素收 25 個像素，其餘只收新的一行 5 個像素。

| Offset | 方向 | 內容 |
|---|---|---|
| `0x0` | write | 一或多個像素，每個 4 bytes `{R, G, B, flag}`。flag = 1 表示新的 5×5 視窗，flag = 0 表示新的一行。一筆交易可以帶多個像素（DMA burst） |
| `0x4` | read | 下一個結果 `{R, G, B, 0}`；還沒算完時會等到算完 |

每次運算的延遲是 `filter_def.h` 的 `FILTER_LATENCY`（目前 10 cycles）。**應改成 HW3 Stratus 合成後量到的 latency**，HW3 尚未實跑，所以先用估計值。

## 軟體

- 一律用 32-bit `volatile` load/store 存取加速器，確保每次是一筆 4-byte 交易。
- `make` 用 CPU 逐字寫入；`make DMA=1` 改成每 5 個像素（20 bytes）一次 DMA burst（DMA buffer 64 bytes）。DMA 是非同步的，而且不會更新狀態暫存器，所以軟體在每次 DMA 後都用阻塞讀取取回結果：能讀到結果，代表這次 DMA 已經做完，buffer 可以重用。

> 修正說明：舊版無法建置——平台 `main.cpp` 綁到不存在的 `sobel_filter`；`MMFilter.h` 把一維陣列當二維用，還引用了未定義的 `SOBEL_FILTER_RESULT_ADDR`。軟體的 x、y 索引互換，`fread` 讀 2 bytes 進 1 byte 的 `bits_per_pixel`，`fread` 被包在 `assert()` 裡（定義 `NDEBUG` 就不會讀檔），而且 mean filter 沒有作用。

## 執行（riscv-vp）

```
$ cp -r riscv-vp/vp/src/platform/basic-acc/*  $EE6470/riscv-vp/vp/src/platform/basic-acc/
$ cp -r riscv-vp/sw/basic-mm                 $EE6470/riscv-vp/sw/
$ cd $EE6470/riscv-vp/vp/build && cmake .. && make install
$ cd $EE6470/riscv-vp/sw/basic-mm
$ make sim            # 不用 DMA
$ make clean && make sim DMA=1
```

輸出是 `lena_std_noise_out.bmp`，可以用 `python ../../../reference/mm_reference.py check lena_std_short_noise.bmp lena_std_noise_out.bmp` 比對。

## 主機測試（不需 RISC-V 工具鏈）

`host_test/` 把同一份 `main.cpp` 以 `-DHOST_TEST` 編譯成主機程式，對加速器的存取轉成 TLM 交易，送到同一份 `MMFilter.h` SystemC 模型：

```
$ cd riscv-vp/sw/basic-mm/host_test
$ make check SYSTEMC_HOME=/path/to/systemc
```

## 驗證狀態與結果

| 項目 | 狀態 |
|---|---|
| 主機測試，DMA 關／開 | **已實跑**（SystemC 2.3.4）：兩種模式輸出都與參考模型逐位元相同 |
| 在 riscv-vp 上 `make sim` | **尚未實跑**（沒有 RISC-V 工具鏈和 riscv-vp 建置環境） |

主機測試的交易數（256×256，實跑）：

| 模式 | CPU 發出的交易 | 加速器寫交易 | 加速器讀交易 | 傳入像素 |
|---|---|---|---|---|
| CPU 逐字寫入 | 398,336 | 332,800 | 65,536 | 332,800 |
| DMA burst | 132,096（含 DMA 暫存器設定） | 66,560 | 65,536 | 332,800 |

傳入像素 = 256 × (25 + 255 × 5) = 332,800。主機測試的 simulated time（9.88 ms／7.22 ms）只用「每次存取 1 個 bus cycle」的簡化模型，**不是 riscv-vp 的時間**，指令執行時間要在 riscv-vp 上量。DMA 在 riscv-vp 上的好處，是把每 5 次 CPU store 換成 4 次 DMA 暫存器寫入加一次 burst；實際省多少要看 riscv-vp 的 bus 與 DMA 時序。
