"""Shared time table T_MS for hardcode.ino.

Reads both cars' routes from hardcode.ino (or from survey dumps), estimates how long each car needs
for each segment at the given speeds, and sets every corner time to the slower car plus a margin.
Both cars then aim at the same corner times, so they stay level.

    python plan_times.py                                   # lengths from hardcode.ino
    python plan_times.py --surv1 car1.txt --surv2 car2.txt # lengths from the survey dumps (USB, A on STOP)
    python plan_times.py --vmax 800 --vapp 400 --win 60    # the menu values the cars will race with
Prints the T_MS line to paste into hardcode.ino.
"""
import argparse
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAMES = {"NONE": 0, "BLUE": 1, "EDGE": 2, "RED": 3, "END": 4}


def arrays(block):
    """name -> list of numbers / names for every `const ... NAME[...] = { ... };` in the block."""
    out = {}
    for name, body in re.findall(r"const\s+\w+\s+(\w+)\[[^\]]*\]\s*=\s*\{([^}]*)\}", block):
        out[name] = [NAMES[x] if x in NAMES else int(x) for x in (s.strip() for s in body.split(","))]
    return out


def routes(ino):
    text = ino.read_text(encoding="utf-8")
    common = arrays(text.split("#if CAR == 1")[0])
    car1 = arrays(text.split("#if CAR == 1")[1].split("#else")[0])
    car2 = arrays(text.split("#else")[1].split("#endif")[0])
    return common, {1: car1, 2: car2}


def survey(path):
    """L_MM line and diagonals from a dump."""
    text = Path(path).read_text(encoding="utf-8", errors="replace")
    L = [int(x) for x in re.search(r"L_MM = \{([^}]*)\}", text).group(1).split(",")]
    d = re.search(r"diag,(-?\d+),(-?\d+)", text)
    return L, [int(d.group(1)), int(d.group(2))] if d else None


def run_events(path):
    """event lines k,det,how,sDet,sTurn,tMs,T,tGo of a dump (A on the STOP screen)"""
    out = []
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        f = line.strip().split(",")
        if len(f) >= 8 and all(x.lstrip("-").isdigit() for x in f):   # 8 fields; 10 since 12-04 (hErr, noneCm)
            out.append([int(x) for x in f[:8]])
    assert len(out) == 12, f"{path}: {len(out)} event lines"
    return out


def trap(d, v0, vmax, v1, a):
    """time to cover d mm from v0 to v1 with cruise vmax, acceleration a (triangle if short)."""
    if d <= 0:
        return 0.0
    vpk = math.sqrt((2 * a * d + v0 * v0 + v1 * v1) / 2)
    vc = min(vmax, vpk)
    d_acc = (vc * vc - v0 * v0) / (2 * a)
    d_dec = (vc * vc - v1 * v1) / (2 * a)
    return (vc - v0) / a + (vc - v1) / a + max(d - d_acc - d_dec, 0) / vc


def turn_time(deg, turnw, lead):
    """gyro turn: rate = min(turnW, 60 + 6 err) deg/s until err < lead, plus 0.1 s for the motors."""
    e_hi = (turnw - 60) / 6
    t, e = 0.0, abs(deg)
    if e > e_hi:
        t += (e - e_hi) / turnw
        e = e_hi
    if e > lead:
        t += math.log((60 + 6 * e) / (60 + 6 * lead)) / 6
    return t + 0.1


def segment_times(car, L, a):
    det, turn = car["DET"], car["TURN"] if "TURN" in car else None
    out, red = [], 0
    for k, Lk in enumerate(L):
        pre = {1: a.preb, 2: a.pree, 3: a.prer}.get(det[k], 0)
        if det[k] in (1, 2, 3):
            zone = a.win + pre                      # crossed at VAPP
            t = trap(Lk - zone, 0, a.vmax, a.vapp, a.acc) + trap(zone, a.vapp, a.vapp, 0, a.acc)
        elif det[k] == 4:
            t = trap(Lk, 0, a.vmax, a.vbump, a.acc)
        else:
            t = trap(Lk, 0, a.vmax, 0, a.acc)
        if det[k] == 3:                             # red: turn a1, diagonal, turn the rest
            a1, dg = car["RED_A1"][red], a.diag[red] if a.diag else car["RED_DIAG"][red]
            ev = turn_time(a1, a.turnw, a.tlead) + trap(dg + a.redend, 0, a.vapp, a.vapp, a.acc) \
                + turn_time(90 - abs(a1), a.turnw, a.tlead)
            red += 1
        elif det[k] == 4:
            ev = 0.0
        else:
            ev = turn_time(90, a.turnw, a.tlead)
        out.append((t, ev))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--vmax", type=float, default=600)
    p.add_argument("--acc", type=float, default=1500)
    p.add_argument("--vapp", type=float, default=300)
    p.add_argument("--vbump", type=float, default=250)
    p.add_argument("--win", type=float, default=120)
    p.add_argument("--preb", type=float, default=55)
    p.add_argument("--pree", type=float, default=64)
    p.add_argument("--prer", type=float, default=30)
    p.add_argument("--redend", type=float, default=40)
    p.add_argument("--turnw", type=float, default=400)
    p.add_argument("--tlead", type=float, default=6)
    p.add_argument("--margin", type=float, default=1.08, help="x the slower car")
    p.add_argument("--surv1")
    p.add_argument("--surv2")
    p.add_argument("--lengths", action="store_true", help="also write the survey lengths into L_MM")
    p.add_argument("--run1", help="dump of a solo car 1 run with TSCL 0 (times measured, not estimated)")
    p.add_argument("--run2")
    p.add_argument("--write", action="store_true", help="write T_MS and GO_MS into hardcode.ino")
    a = p.parse_args()

    common, cars = routes(HERE / "hardcode.ino")
    lengths = {}
    a.diag = None
    for c in (1, 2):
        cars[c]["TURN"] = common["TURN"]
        surv = getattr(a, f"surv{c}")
        if surv:
            lengths[c], d = survey(surv)
            if c == 2 and d and min(d) > 0:
                a.diag = d
        else:
            lengths[c] = cars[c]["L_MM"]
    st = {c: segment_times(cars[c], lengths[c], a) for c in (1, 2)}

    if a.run1 and a.run2:                       # measured: drive time tMs - tGo, event time next tGo - tMs
        for c in (1, 2):
            ev = run_events(getattr(a, f"run{c}"))
            st[c] = [((ev[k][5] - ev[k][7]) / 1000,
                      ((ev[k + 1][7] - ev[k][5]) / 1000 + 0.05) if k + 1 < len(ev) else 0.0)
                     for k in range(len(ev))]
        print("times from the solo runs")
    T, GO, now = [], [0], 0.0
    print(" k  car1: L    run  turn |  car2: L    run  turn |   slot   T_ms")
    for k in range(len(common["TURN"])):
        need = max(st[c][k][0] for c in (1, 2)) * a.margin
        now += need
        T.append(round(now * 1000 / 10) * 10)
        print(f"{k:2d}  {lengths[1][k]:9d} {st[1][k][0]:5.2f} {st[1][k][1]:5.2f} |"
              f" {lengths[2][k]:9d} {st[2][k][0]:5.2f} {st[2][k][1]:5.2f} | {need:6.2f} {T[-1]:6d}")
        now += max(st[c][k][1] for c in (1, 2))
        GO.append(round(now * 1000 / 10) * 10)
    GO = GO[:len(T)]
    print(f"\nfinish at about {T[-1] / 1000:.1f} s")
    lines = {"T_MS": "const uint16_t T_MS[NSEG] = { " + ", ".join(str(x) for x in T) + " };",
             "GO_MS": "const uint16_t GO_MS[NSEG] = { " + ", ".join(str(x) for x in GO) + " };"}
    print("\n".join(lines.values()))
    if a.write:
        ino = HERE / "hardcode.ino"
        text = ino.read_text(encoding="utf-8")
        for name, line in lines.items():
            text, n = re.subn(r"const uint16_t " + name + r"\[NSEG\] = \{[^}]*\};", line, text)
            assert n == 1, name
        if a.lengths:                                   # survey lengths into each car's L_MM
            blocks = text.split("#else")
            for c, i in ((1, 0), (2, 1)):
                if getattr(a, f"surv{c}"):
                    ln = "const int16_t L_MM[NSEG] = { " + ", ".join(str(x) for x in lengths[c]) + " };"
                    blocks[i], n = re.subn(r"const int16_t L_MM\[NSEG\] = \{[^}]*\};", ln, blocks[i], count=1)
                    assert n == 1, f"L_MM car {c}"
            text = "#else".join(blocks)
        ino.write_text(text, encoding="utf-8")
        print("written to hardcode.ino")


if __name__ == "__main__":
    main()
