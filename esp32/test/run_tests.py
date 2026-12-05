#!/usr/bin/env python3
"""Build test_esp.c with the host gcc and check apf.c against
code/swarm_simulation/potential_field.py and the report's formation results,
and the protocol master against a simulated slave.

  python3 run_tests.py
"""

import os
import random
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN = os.path.join(HERE, "..", "main")
SHARED = os.path.join(HERE, "..", "..", "shared")
SWARM = os.path.join(HERE, "..", "..", "swarm_simulation")
BUILD = os.path.join(HERE, "build")
EXE = os.path.join(BUILD, "test_esp")
failures = 0


def check(cond, msg):
    global failures
    if not cond:
        failures += 1
        print("FAIL:", msg)


def run(mode, stdin=""):
    r = subprocess.run([EXE, mode], input=stdin, capture_output=True, text=True)
    return r.returncode, r.stdout


def main():
    os.makedirs(BUILD, exist_ok=True)
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", MAIN, "-I", os.path.join(SHARED, "inc"),
                    os.path.join(HERE, "test_esp.c"), os.path.join(MAIN, "apf.c"),
                    os.path.join(MAIN, "protocol_master.c"),
                    os.path.join(SHARED, "src", "hardware_protocol.c"),
                    os.path.join(SHARED, "src", "software_crc.c"),
                    "-lm", "-o", EXE], check=True)

    sys.path.insert(0, SWARM)
    import potential_field as pf          # the report's simulation code

    rng = random.Random(3)
    rows, ref = [], []
    for _ in range(300):
        pos = np.array([[rng.uniform(0, 1), rng.uniform(0, 1)] for _ in range(rng.randint(1, 6))])
        pos[1:] = pos[0] + (pos[1:] - pos[0]) * 0.2      # neighbours often inside rho_0
        goal = np.array([rng.uniform(0, 1), rng.uniform(0, 1)])
        if rng.random() < 0.3:
            goal = pos[0] + rng.uniform(-0.01, 0.01)       # quadratic zone
        v = pf.attr_f(pos[0], goal) + pf.rep_f(pos, 0)
        v *= min(1.0, 0.2 / max(np.linalg.norm(v), 1e-9))  # formation.py limit
        ref.append(v)
        rows.append(" ".join([*(f"{x:.8f}" for x in [*pos[0], *goal]), str(len(pos) - 1),
                              *(f"{x:.8f}" for x in pos[1:].ravel())]))
    _, out = run("vel", "\n".join(rows))
    worst = max(np.abs(np.array(list(map(float, l.split()))) - r).max()
                for l, r in zip(out.split("\n"), ref))
    print(f"apf velocity: 300 random cases, worst abs. error vs potential_field.py {worst:.2e} m/s")
    check(worst < 1e-5, "apf differs from potential_field.py")

    for mode in ("formation", "master"):
        code, out = run(mode)
        print(out.strip())
        check(code == 0, mode)
    print("ALL PASSED" if failures == 0 else f"{failures} FAILURES")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
