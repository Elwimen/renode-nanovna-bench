# renode-nanovna-bench: scaling the LCD picture. GPLv3 or later (see LICENSE).
#
# The picture comes as RGB565 (what the ST7796S holds); every scaler returns RGB888 of the size asked.
#   Nearest   each LCD pixel a block: exact, blocky at fractional zooms
#   Smooth    Lanczos: soft, no blocks
#   Sharp     nearest to the next whole zoom, then an area average down: crisp edges, even at 1.5x
#   Scale2x   EPX / AdvMAME2x (Andrea Mazzoleni's rules): rounds off staircase edges of plain colours,
#             leaves anti-aliased edges alone; 4x by doing it twice, then an area average to the size
import numpy as np
import cv2

MODES = ["Sharp", "Scale2x", "Smooth", "Nearest"]


def rgb565_to_rgb888(p):
    r = (p >> 11) & 0x1F
    g = (p >> 5) & 0x3F
    b = p & 0x1F
    return np.dstack(((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2))).astype(np.uint8)


def scale2x(p):
    """EPX / Scale2x on any array of exact pixel values (H, W) -> (2H, 2W)."""
    e = np.pad(p, 1, mode="edge")
    a = e[:-2, 1:-1]    # above
    c = e[1:-1, :-2]    # left
    b = e[1:-1, 2:]     # right
    d = e[2:, 1:-1]     # below
    out = np.empty((p.shape[0] * 2, p.shape[1] * 2), dtype=p.dtype)
    out[0::2, 0::2] = np.where((c == a) & (c != d) & (a != b), a, p)
    out[0::2, 1::2] = np.where((a == b) & (a != c) & (b != d), b, p)
    out[1::2, 0::2] = np.where((d == c) & (d != b) & (c != a), c, p)
    out[1::2, 1::2] = np.where((b == d) & (b != a) & (d != c), d, p)
    return out


def _fit(rgb, w, h):
    if rgb.shape[1] == w and rgb.shape[0] == h:
        return rgb
    interp = cv2.INTER_AREA if rgb.shape[1] > w else cv2.INTER_LANCZOS4
    return cv2.resize(rgb, (w, h), interpolation=interp)


def upscale(p565, w, h, mode):
    """p565: (H, W) uint16 RGB565 -> (h, w, 3) uint8 RGB."""
    if mode == "Nearest":
        return cv2.resize(rgb565_to_rgb888(p565), (w, h), interpolation=cv2.INTER_NEAREST)
    if mode == "Smooth":
        return _fit(rgb565_to_rgb888(p565), w, h)
    if mode == "Scale2x":
        p = scale2x(p565)
        while p.shape[1] < w:
            p = scale2x(p)
        return _fit(rgb565_to_rgb888(p), w, h)
    # Sharp
    k = int(np.ceil(max(w / p565.shape[1], h / p565.shape[0])))
    big = np.repeat(np.repeat(rgb565_to_rgb888(p565), k, axis=0), k, axis=1)
    return _fit(big, w, h)
