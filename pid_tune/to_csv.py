#!/usr/bin/env python3
"""Convert a raw g_log dump (float32, N x 3) to CSV and print a summary.
A closed-loop run also has <name>.duty.bin (g_duty, N x 2), added as columns."""
import struct
import sys
from pathlib import Path

src = Path(sys.argv[1])
rows = list(struct.iter_unpack("<3f", src.read_bytes()))
dst = src.with_suffix(".csv")
duty_src = src.with_suffix(".duty.bin")
with dst.open("w") as f:
    if duty_src.exists():
        duty = list(struct.iter_unpack("<2f", duty_src.read_bytes()))
        f.write("time_ms,enc1_counts,enc2_counts,duty1,duty2\n")
        f.writelines(f"{t:.0f},{a:.0f},{b:.0f},{d1:.4f},{d2:.4f}\n"
                     for (t, a, b), (d1, d2) in zip(rows, duty))
    else:
        f.write("time_ms,enc1_counts,enc2_counts\n")
        f.writelines(f"{t:.0f},{a:.0f},{b:.0f}\n" for t, a, b in rows)

print(f"{len(rows)} samples, t = {rows[0][0]:.0f}..{rows[-1][0]:.0f} ms -> {dst}")
half = rows[len(rows) // 2]
dt = (rows[-1][0] - half[0]) / 1000
for i, name in ((1, "encoder 1"), (2, "encoder 2")):
    print(f"{name}: total {rows[-1][i]:.0f} counts, "
          f"mean speed over 2nd half {(rows[-1][i] - half[i]) / dt:.0f} counts/s")
