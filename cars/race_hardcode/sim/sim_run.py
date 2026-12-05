"""Run hardcode.ino (unchanged C++) for both cars on the simulated track and report.

Needs the venv with ziglang, numpy, pillow:  python sim_run.py
    sim_run.py                                   # default menu values
    sim_run.py vMax=900 vApp=450 win=60          # menu values (names as in Params)
    sim_run.py spdK=0.9 encK=1.02 gyroK=0.99     # car imperfections (see sim_host.cpp)
    sim_run.py --cars 2 --png out.png --quiet
Prints, per corner: detected or not, where the turn started compared with the corner in the diagram,
time vs the time table; then how far apart the two cars were. Draws both paths on the map.
"""
import argparse
import csv
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUILD = HERE / "sim_build"
PX = 1.45
START = {1: (370, 724, 180), 2: (365, 842, 180)}          # axle px, heading (screen, 180 = west)
CORNERS = {                                              # where each turn should start, px (diagram)
    1: ["A", 292, 724, "1", 292, 337, "2", 640, 337, "3", 640, 842, "4", 189, 842, "5", 189, 230,
        "B", 741, 230, "C", 741, 842, "D", 1261, 842, "E", 1261, 230, "F", 940, 230],
    2: ["4", 189, 842, "5", 189, 230, "B", 741, 230, "red1", 735, 850, "ringBL", 92, 960, "ringTL", 92, 122,
        "red2", 800, 122, "7", 844, 724, "8", 1164, 724, "G", 1164, 342, "9", 1068, 342],
}
DETS = ["NONE", "BLUE", "EDGE", "RED", "END"]


def build(car, zig):
    BUILD.mkdir(exist_ok=True)
    exe = BUILD / f"sim_car{car}.exe"
    srcs = [HERE.parent / "hardcode.ino", HERE / "sim_host.cpp", HERE / "sim_mock" / "Pololu3piPlus32U4.h"]
    if not exe.exists() or exe.stat().st_mtime < max(s.stat().st_mtime for s in srcs):
        r = subprocess.run(zig + ["c++", "-std=c++17", "-O2", "-Isim_mock", f"-DCAR={car}", "sim_host.cpp",
                                  "-o", str(exe)], cwd=HERE, capture_output=True, text=True)
        if r.returncode:
            sys.exit(r.stderr)
    return exe


def run(car, exe, args, off=(0, 0, 0)):
    """-> summary (car, mode, ms, misses), events, trace [(t on the race clock, x px, y px)], end px.
    off = start error: mm forward, mm left, deg left"""
    trace = BUILD / f"trace_car{car}.csv"
    x, y, h = START[car]
    hr = math.radians(h)
    x += (off[0] * math.cos(hr) + off[1] * math.sin(hr)) / PX
    y += (-off[0] * math.sin(hr) + off[1] * math.cos(hr)) / PX
    h += off[2]
    r = subprocess.run([str(exe), str(HERE / "sim_map.bin"), str(trace), str(x), str(y), str(h)] + args,
                       capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    (BUILD / f"dump_car{car}.txt").write_text(r.stdout, encoding="utf-8")   # same text as A on the car
    lines = r.stdout.strip().splitlines()
    head = [int(v) for v in lines[0].split(",")]
    ev = [[int(v) for v in l.split(",")] for l in lines[1:13]]
    kv = {l.split(",")[0]: l.split(",")[1:] for l in lines[13:]}
    t0 = float(kv["t0"][0])
    with open(trace) as f:
        tr = [(float(r["t"]) - t0, float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]
    return head, ev, [p for p in tr if p[0] >= 0], kv


def pos_at(tr, t):
    for row in tr:
        if row[0] >= t:
            return row[1], row[2]
    return tr[-1][1], tr[-1][2]


def report(car, head, ev, tr, kv, quiet):
    c = CORNERS[car]
    worst, rows = 0.0, []
    for k, e in enumerate(ev):
        _, det, how, sdet, sturn, tms, T, *_ = e
        if det == 4:
            rows.append(f"  {k:2d} wall    END   {'ok ' if how == 1 else '-- '}  {sdet:5d} {sturn:5d} |"
                        f"                       | {tms / 1000:5.2f} / {T / 1000:5.2f}")
            continue
        name, cx, cy = c[3 * k], c[3 * k + 1], c[3 * k + 2]
        px, py = pos_at(tr, tms / 1000)
        d = math.hypot(px - cx, py - cy) * PX
        worst = max(worst, d)
        rows.append(f"  {k:2d} {name:7s} {DETS[det]:5s} {['---', 'saw', 'MISS'][how]:4s} {sdet:5d} {sturn:5d} |"
                    f" ({px:6.1f},{py:6.1f}) {d:4.0f} | {tms / 1000:5.2f} / {T / 1000:5.2f}")
    done = ev[11][2] == 1
    print(f"car {car}: {'DONE' if done else 'NOT DONE'} {head[2] / 1000:.2f} s, misses {head[3]}, "
          f"worst corner {worst:.0f} mm, diag {kv.get('diag')}")
    if not quiet:
        print("   k corner  det   how   sDet sTurn | turn start px    mm | t / T (s)")
        print("\n".join(rows))
    return done, head[2], head[3], worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cars", default="12")
    ap.add_argument("--png", default=str(BUILD / "paths.png"))
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--off", default="0,0,0", help="start error: mm forward, mm left, deg left")
    a, rest = ap.parse_known_args()
    zig = [sys.executable, "-m", "ziglang"]
    if not (HERE / "sim_map.bin").exists():
        subprocess.run([sys.executable, str(HERE / "sim_map.py")], check=True)
    traces, results = {}, {}
    for ch in a.cars:
        car = int(ch)
        head, ev, tr, kv = run(car, build(car, zig), rest, [float(v) for v in a.off.split(",")])
        results[car] = report(car, head, ev, tr, kv, a.quiet)
        traces[car] = tr
    if len(traces) == 2:
        gaps = [(math.hypot(p1[1] - p2[1], p1[2] - p2[2]) * PX, p1[0]) for p1, p2 in zip(traces[1], traces[2])]
        print(f"cars apart: min {min(gaps)[0]:.0f} mm, max {max(gaps)[0]:.0f} mm at {max(gaps)[1]:.1f} s "
              f"(lanes about 145 mm apart)")
    from PIL import Image, ImageDraw
    im = Image.open(HERE / "sim_map_check.png").convert("RGB")
    dr = ImageDraw.Draw(im)
    for car, col in ((1, (255, 120, 0)), (2, (220, 0, 200))):
        if car in traces:
            dr.line([(x, y) for _, x, y in traces[car]], fill=col, width=3)
    im.save(a.png)
    if not a.quiet:
        print(f"paths: {a.png}")
    return results


if __name__ == "__main__":
    main()
