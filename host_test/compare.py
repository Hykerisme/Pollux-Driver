#!/usr/bin/env python3
"""Compare the firmware port render against the studio reference render."""

import struct
import sys
import zlib

from ppm_to_png import read_ppm, write_png


def unpack565(c):
    r5 = (c >> 11) & 0x1F
    g6 = (c >> 5) & 0x3F
    b5 = c & 0x1F
    return ((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2))


def main():
    ref_w, ref_h, ref = read_ppm("host_test/studio_ref.ppm")
    our_w, our_h, ours = read_ppm("host_test/frame_div1.ppm")
    assert (ref_w, ref_h) == (our_w, our_h)

    # Our PPM is RGB; the studio reference renderer wrote RGB565 pixels with
    # its own unpacking, so both are already RGB here.

    W, H = ref_w, ref_h
    cx = cy = (W - 1) / 2.0
    radius = W / 2.0 - 0.5

    total = 0
    diff_sum = 0
    over8 = 0
    over32 = 0
    side = bytearray(W * 3 * 2 * H)
    diff_img = bytearray(W * 3 * H)

    for y in range(H):
        for x in range(W):
            idx = (y * W + x) * 3
            rr, rg, rb = ref[idx], ref[idx + 1], ref[idx + 2]
            or_, og, ob = ours[idx], ours[idx + 1], ours[idx + 2]
            inside = (x - cx) ** 2 + (y - cy) ** 2 <= radius * radius
            d = max(abs(rr - or_), abs(rg - og), abs(rb - ob))
            if inside:
                total += 1
                diff_sum += d
                if d > 8:
                    over8 += 1
                if d > 32:
                    over32 += 1
                amp = min(255, d * 8)
                diff_img[idx:idx + 3] = bytes((amp, amp // 2, 255 - amp))
            else:
                diff_img[idx:idx + 3] = bytes((0, 0, 0))
            # side by side
            base = (y * W * 2 + x) * 3
            side[base:base + 3] = bytes((rr, rg, rb))
            side[base + W * 3:base + W * 3 + 3] = bytes((or_, og, ob))

    print(f"inside pixels={total}")
    print(f"mean |diff|={diff_sum / total:.2f}  >8: {100.0 * over8 / total:.2f}%  "
          f">32: {100.0 * over32 / total:.2f}%")
    write_png("host_test/compare_side.png", W * 2, H, bytes(side))
    write_png("host_test/compare_diff.png", W, H, bytes(diff_img))


if __name__ == "__main__":
    sys.exit(main())
