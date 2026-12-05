"""Sensor map from the track diagram: what a calibrated 3pi+ line sensor (0..1000) reads at each pixel.

Colours of the diagram -> readings (from the cars' notes in 版本记录.txt):
  black tape 1000 | floor 150 | red 15 | blue square / start box 350 | yellow 60 | green 300
The orange / pink route lines drawn on the diagram are filled from the surrounding pixels.
Readings are blurred over about 7 mm (one sensor spot).

    python sim_map.py            # writes sim_map.bin (uint16 w, h, then w*h uint16) and sim_map_check.png
Classes: 0 floor, 1 black, 2 red, 3 blue, 4 yellow, 5 green.
"""
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
DIAGRAM = HERE.parent / "赛道示意图_两车路线与蓝块编号_1204.jpg"
MM_PER_PX = 1.45
#            floor black  red  blue  yellow green
VALUES = np.array([150, 1000, 15, 350, 60, 300], dtype=float)
PALETTE = np.array([[255, 255, 255], [10, 3, 0], [248, 62, 80], [10, 100, 250],
                    [255, 210, 5], [0, 181, 146]], dtype=float)


def box(a, r):
    """mean over a (2r+1)^2 window, edges clamped."""
    p = np.pad(a, r, mode="edge")
    c = p.cumsum(0).cumsum(1)
    c = np.pad(c, ((1, 0), (1, 0)))
    n = 2 * r + 1
    return (c[n:, n:] - c[:-n, n:] - c[n:, :-n] + c[:-n, :-n]) / (n * n)


def build(blue=350):
    rgb = np.asarray(Image.open(DIAGRAM).convert("RGB"), dtype=float)
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    # route lines: orange (190,108,60) and pink (184,83,115) and their anti-aliased edges
    line = (r > 100) & (r < 225) & (g > 30) & (g < 140) & (np.abs(r - g) > 50) & ~((r > 225) & (g < 90))
    d = ((rgb[..., None, :] - PALETTE[None, None]) ** 2).sum(-1)
    cls = d.argmin(-1)
    for k in (3, 4, 5):                       # blue / yellow / green only in solid patches (no JPEG fringes)
        fringe = (cls == k) & (box((cls == k).astype(float), 3) < 0.6)
        cls[fringe] = d[fringe][:, :2].argmin(-1)   # floor or black
    # fill line pixels: majority class of the non-line pixels around them
    ok = ~line
    best, best_n = np.zeros_like(cls), np.zeros(cls.shape)
    for k in range(len(PALETTE)):
        n = box(((cls == k) & ok).astype(float), 6)
        better = n > best_n
        best[better], best_n[better] = k, n[better]
    cls = np.where(line, best, cls)
    vals = VALUES.copy()
    vals[3] = blue
    v = box(vals[cls], 2)
    return cls, np.clip(v, 0, 1000).astype(np.uint16)


def main():
    cls, v = build()
    h, w = v.shape
    with open(HERE / "sim_map.bin", "wb") as f:   # reading in bits 0-11, colour class in bits 12-14
        np.array([w, h], dtype=np.uint16).tofile(f)
        (v | (cls.astype(np.uint16) << 12)).astype(np.uint16).tofile(f)
    colours = np.array([[235, 235, 235], [20, 20, 20], [230, 50, 50], [40, 90, 240], [240, 200, 0], [0, 170, 140]],
                       dtype=np.uint8)
    Image.fromarray(colours[cls]).save(HERE / "sim_map_check.png")
    print(f"{w} x {h} px, {w * MM_PER_PX:.0f} x {h * MM_PER_PX:.0f} mm; classes:",
          {k: int((cls == i).sum()) for i, k in enumerate(["floor", "black", "red", "blue", "yellow", "green"])})


if __name__ == "__main__":
    main()
