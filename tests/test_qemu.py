#!/usr/bin/env python3
"""Runs tests/replay.c on the PC and on an emulated Cortex-M4F, and compares them.

Usage: test_qemu.py <pc program> <target program>...    (one per motor)
"""
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

QEMU = ["qemu-system-arm", "-M", "mps2-an386", "-display", "none", "-monitor", "none", "-serial", "stdio",
        "-icount", "shift=5", "-kernel"]
BUDGET = 5000  # clock cycles per PWM period: 100 MHz / 20 kHz
STATES = {1: "catch", 2: "align", 3: "ramp", 4: "run"}


def lines(text):
    """'motor 0 t 50 state 2' becomes ('motor 0', {'t': 50, 'state': 2})"""
    out = []
    for words in map(str.split, text.splitlines()):
        head = 1 if words[0] in ("time", "end") else 2
        out.append((" ".join(words[:head]), {k: int(v) for k, v in zip(words[head::2], words[head + 1::2])}))
    return out


def emulate(program):
    target = subprocess.Popen(QEMU + [program], stdout=subprocess.PIPE, text=True)
    text = ""
    for line in target.stdout:
        text += line
        if line.startswith("end"):
            break
    target.kill()
    return text


def main():
    pc = subprocess.run([sys.argv[1]], capture_output=True, text=True, check=True).stdout
    with ThreadPoolExecutor() as pool:
        parts = [lines(text) for text in pool.map(emulate, sys.argv[2:])]
    a = [x for x in lines(pc) if x[1] and x[0] != "time"]
    b = [x for part in parts for x in part if x[1] and x[0] != "time"]
    if [n for n, _ in a] != [n for n, _ in b]:
        sys.exit(f"different output: {len(a)} lines on the PC, {len(b)} on the target")
    # The two round differently, and noise makes the runs drift apart slightly.
    limit = {"t": 0, "state": 0, "speed": 10, "angle": 200, "iq": 600, "r": 400, "ld": 2000, "lq": 2000, "flux": 2000}
    worst = dict.fromkeys(limit, 0)
    for (name, x), (_, y) in zip(a, b):
        for key in x:
            worst[key] = max(worst[key], abs(x[key] - y[key]))
    print(f"{sum(n.startswith('motor') for n, _ in a)} points of 3 motors compared with the PC. Largest differences: "
          f"speed {worst['speed']} rad/s, angle {worst['angle'] / 100:.1f} degrees, current {worst['iq'] / 1000:.2f} A")
    bad = [k for k in limit if worst[k] > limit[k]]
    finals = [y for n, y in b if n.startswith("motor") and y["t"] == 1250]
    if [f["state"] for f in finals] != [4, 4, 4]:
        bad.append("final state")
    print("instructions per step, of about", BUDGET, "clock cycles available at 100 MHz and 20 kHz:")
    for state, word in STATES.items():
        times = [y for part in parts for n, y in part if n == "time" and y["state"] == state]
        mean, most = (round(max(y[k] for y in times) / 0.8) for k in ("mean", "longest"))
        print(f"  {word:6} mean {mean:5}  longest {most:5}")
        if not 100 < most < BUDGET // 3:
            bad.append("time")
    print("FAILED: " + ", ".join(bad) if bad else "ok")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
