#!/usr/bin/env python3
"""Reference model for the EE6470 median + mean filter (numpy only).

Definition (the same one every SystemC model in these homeworks implements):

  1. The input image is zero-padded by 2 pixels on every side.
  2. Median stage : med(x, y) = median of the 3x3 padded-input block centred
     at (x, y), for x in [-1, W] and y in [-1, H].
  3. Mean stage   : out(x, y) = (sum of MASK * 3x3 block of med centred at
     (x, y)) // 10, with MASK = [[1,1,1],[1,2,1],[1,1,1]].

Each colour channel is processed independently.

Usage:
  mm_reference.py gen   <in.bmp> <golden.bmp>   write the expected output
  mm_reference.py check <in.bmp> <out.bmp>      compare a simulation output
"""
import sys

import numpy as np

MASK = np.array([[1, 1, 1], [1, 2, 1], [1, 1, 1]], dtype=np.int64)


def read_bmp(path):
    raw = open(path, "rb").read()
    offset = int.from_bytes(raw[10:14], "little")
    width = int.from_bytes(raw[18:22], "little")
    height = int.from_bytes(raw[22:26], "little")
    bpp = int.from_bytes(raw[28:30], "little") // 8
    if bpp != 3 or (width * 3) % 4 != 0:
        raise SystemExit(f"{path}: only 24-bit BMPs without row padding are supported")
    data = np.frombuffer(raw, dtype=np.uint8, count=width * height * 3, offset=offset)
    return data.reshape(height, width, 3)


def write_bmp(path, img):
    """Writes the same 54-byte header the SystemC testbenches write."""
    height, width, _ = img.shape
    header = bytearray(54)
    header[0:2] = b"BM"
    header[2:6] = (width * height * 3 + 54).to_bytes(4, "little")
    header[10:14] = (54).to_bytes(4, "little")
    header[14:18] = (40).to_bytes(4, "little")
    header[18:22] = width.to_bytes(4, "little")
    header[22:26] = height.to_bytes(4, "little")
    header[26:28] = (1).to_bytes(2, "little")
    header[28:30] = (24).to_bytes(2, "little")
    with open(path, "wb") as f:
        f.write(header)
        f.write(img.astype(np.uint8).tobytes())


def windows3x3(a):
    """All 3x3 blocks of a 2-D array, as an array of shape (h-2, w-2, 9)."""
    h, w = a.shape
    return np.stack(
        [a[v : v + h - 2, u : u + w - 2] for v in range(3) for u in range(3)], axis=-1
    )


def median_mean(img):
    out = np.empty_like(img)
    for c in range(3):
        padded = np.pad(img[:, :, c].astype(np.int64), 2)       # (H+4, W+4)
        med = np.sort(windows3x3(padded), axis=-1)[:, :, 4]     # (H+2, W+2)
        acc = (windows3x3(med) * MASK.reshape(9)).sum(axis=-1)  # (H, W)
        out[:, :, c] = acc // 10
    return out


def main(argv):
    if len(argv) != 4 or argv[1] not in ("gen", "check"):
        raise SystemExit(__doc__)
    expected = median_mean(read_bmp(argv[2]))
    if argv[1] == "gen":
        write_bmp(argv[3], expected)
        print(f"wrote {argv[3]}")
        return 0
    actual = read_bmp(argv[3])
    if actual.shape != expected.shape:
        print(f"FAIL: shape {actual.shape} != expected {expected.shape}")
        return 1
    diff = np.abs(actual.astype(np.int64) - expected.astype(np.int64))
    bad = int((diff != 0).sum())
    if bad:
        print(f"FAIL: {bad} of {diff.size} bytes differ (max abs diff {int(diff.max())})")
        return 1
    print(f"PASS: {argv[3]} matches the reference ({diff.size} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
