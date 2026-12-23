#!/usr/bin/env python3
"""Draws docs/run.png: a start, a load step, a run to top speed and a stop to low speed.

Usage: plot.py <campaign program> <picture> [motor 0..2]
"""
import csv
import io
import subprocess
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e4e4e4"
NAMES = ["industrial 24 V motor", "small drone motor", "motor with buried magnets"]


def main():
    motor = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    text = subprocess.run([sys.argv[1], "trace", str(motor)], capture_output=True, text=True, check=True).stdout
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(io.StringIO(text))]
    t = [r["t"] for r in rows]
    closed = next(r["t"] for r in rows if r["state"] == 4)
    plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": INK, "xtick.color": MUTED,
                         "ytick.color": MUTED, "axes.edgecolor": GRID, "font.family": "DejaVu Sans"})
    fig, axes = plt.subplots(3, 1, figsize=(9, 7.4), sharex=True, height_ratios=[1.3, 1, 1])
    top, middle, low = axes
    top.plot(t, [r["command"] for r in rows], color=MUTED, lw=1.2, ls=(0, (4, 3)), label="commanded")
    top.plot(t, [r["speed"] for r in rows], color=BLUE, lw=2, label="simulated motor")
    top.set_title("Speed, electrical rad/s", loc="left", fontsize=10)
    top.legend(frameon=False, loc="upper left", ncols=2)
    middle.plot(t, [r["iq"] for r in rows], color=BLUE, lw=1.4, label="torque current (q)")
    middle.plot(t, [r["id"] for r in rows], color=ORANGE, lw=1.4, label="field current (d)")
    middle.set_title("Motor current, A", loc="left", fontsize=10)
    middle.legend(frameon=False, loc="upper right", ncols=2)
    run = [r for r in rows if r["state"] == 4]
    low.plot([r["t"] for r in run], [r["angle_error"] for r in run], color=BLUE, lw=1.2)
    low.set_title("Error of the estimated rotor angle once it is used, degrees", loc="left", fontsize=10)
    low.set_xlabel("seconds")
    limit = max(10.0, max(abs(r["angle_error"]) for r in run) * 1.1)
    low.set_ylim(-limit, limit)
    for ax in axes:
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(length=0)
        ax.margins(x=0)
        for x in (closed, 1.0, 1.5, 2.0):
            ax.axvline(x, color=GRID, lw=1, zorder=0)
    high = top.get_ylim()[1]
    top.set_ylim(top=high * 1.25)
    for x, word in ((closed, "angle taken over"), (1.0, "50 % load"), (1.5, "full speed"), (2.0, "10 % speed")):
        top.text(x + 0.01, 0.02, word, fontsize=8.5, color=MUTED, transform=top.get_xaxis_transform(), va="bottom")
    fig.suptitle(f"Simulated {NAMES[motor]}", x=0.01, ha="left", fontsize=12)
    fig.tight_layout()
    fig.savefig(sys.argv[2], dpi=130)


if __name__ == "__main__":
    main()
