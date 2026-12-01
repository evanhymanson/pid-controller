#!/usr/bin/env python3
"""Plot dc_motor_sim output.  Usage: python3 scripts/plot_sim.py docs/dc_motor_sim.csv docs/response.png"""
import sys

import matplotlib.pyplot as plt
import numpy as np

csv_path = sys.argv[1] if len(sys.argv) > 1 else "dc_motor_sim.csv"
out_path = sys.argv[2] if len(sys.argv) > 2 else "response.png"

d = np.genfromtxt(csv_path, delimiter=",", names=True)
series = [("none", "No anti-windup", "#c0392b"),
          ("clamp", "Clamping", "#2e86c1"),
          ("backcalc", "Back-calculation", "#239b56")]

fig, ax1 = plt.subplots(figsize=(10, 5))
ax1.plot(d["t"], d["r"], "k--", lw=1.2, label="Setpoint")
for key, label, color in series:
    ax1.plot(d["t"], d[f"y_{key}"], color=color, lw=1.6, label=label)
ax1.axvline(4.5, color="gray", lw=0.8, ls=":")
ax1.text(4.55, 3, "load torque step", color="gray", fontsize=9)
ax1.set_ylabel("Speed [rad/s]")
ax1.set_title("DC motor speed control: what anti-windup fixes")
ax1.legend(loc="upper right", frameon=False)
ax1.grid(alpha=0.3)

ax1.set_xlabel("Time [s]")

fig.tight_layout()
fig.savefig(out_path, dpi=150)
print(f"Wrote {out_path}")
