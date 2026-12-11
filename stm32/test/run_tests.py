#!/usr/bin/env python3
"""Build test_host.c with the host gcc and check the firmware math against the
report formulas and the Python simulations (simulation/).

  python3 run_tests.py        (from any directory)
"""

import ast
import binascii
import math
import os
import random
import struct
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STM = os.path.join(HERE, "..")
SHARED = os.path.join(STM, "..", "shared")
SIM = os.path.join(STM, "..", "..", "simulation")
BUILD = os.path.join(HERE, "build")
EXE = os.path.join(BUILD, "test_host")

failures = 0


def check(cond, msg):
    global failures
    if not cond:
        failures += 1
        print("FAIL:", msg)


def build():
    os.makedirs(BUILD, exist_ok=True)
    cmd = ["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-D_DEFAULT_SOURCE",
           "-I", os.path.join(STM, "Core", "Inc"), "-I", os.path.join(SHARED, "inc"),
           os.path.join(HERE, "test_host.c"),
           os.path.join(STM, "Core", "Src", "control_law.c"),
           os.path.join(STM, "Core", "Src", "trajectory.c"),
           os.path.join(SHARED, "src", "hardware_protocol.c"),
           os.path.join(SHARED, "src", "software_crc.c"),
           "-lm", "-o", EXE]
    subprocess.run(cmd, check=True)


def run(mode, stdin=""):
    r = subprocess.run([EXE, mode], input=stdin, capture_output=True, text=True, cwd=BUILD)
    return r.returncode, r.stdout


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---- reference formulas, as written in the simulations ----------------------
def kanayama_py(xr, yr, thr, vr, wr, xc, yc, thc, kx=2, ky=4 / 0.14**2, kt=4 / 0.14):
    """simulation/stable_sim_circle.py, StableTracking.compute_error/control_loop"""
    T = np.array([[np.cos(thc), np.sin(thc), 0], [-np.sin(thc), np.cos(thc), 0], [0, 0, 1]])
    xe, ye, the = T @ np.array([xr - xc, yr - yc, thr - thc])
    return kx * xe + vr * np.cos(the), wr + vr * (ky * ye + kt * np.sin(the))


def pose_py(xr, yr, thr, xc, yc, thc, kr=2, ka=4, kp=1):
    """simulation/pose_sim.py, Stabilize.polar_error/control_loop"""
    s, c = np.sin(thr), np.cos(thr)
    x = c * (xc - xr) + s * (yc - yr)
    y = -s * (xc - xr) + c * (yc - yr)
    theta = thc - thr
    r = np.hypot(x, y)
    phi = np.arctan2(y, x)
    alpha = np.arctan2(np.sin(theta - phi), np.cos(theta - phi))
    v = -kr * r * np.cos(alpha)
    w = -kr * np.cos(alpha) * np.sinc(alpha / np.pi) * (alpha - kp * phi) - ka * alpha
    return v, w


def hermite_class():
    """CubicHermiteSpline of simulation/interpolate_computation.py (the module
    itself plots at import, so only the class is taken)"""
    src = open(os.path.join(SIM, "interpolate_computation.py")).read()
    tree = ast.parse(src)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "CubicHermiteSpline")
    ns = {"np": np}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "spline", "exec"), ns)
    return ns["CubicHermiteSpline"]


# ---- tests -------------------------------------------------------------------
def test_kanayama():
    rng = random.Random(1)
    rows = []
    for _ in range(300):
        thc = rng.uniform(-3, 3)
        rows.append((rng.uniform(-1, 1), rng.uniform(-1, 1), thc + rng.uniform(-1.5, 1.5),
                     rng.uniform(0, 0.3), rng.uniform(-2, 2),
                     rng.uniform(-1, 1), rng.uniform(-1, 1), thc))
    _, out = run("kan", "\n".join(" ".join(f"{v:.7f}" for v in r) for r in rows))
    worst = 0
    for r, line in zip(rows, out.split("\n")):
        v, w = map(float, line.split())
        pv, pw = kanayama_py(*r)
        worst = max(worst, abs(v - pv) / (1 + abs(pv)), abs(w - pw) / (1 + abs(pw)))
    print(f"kanayama: 300 random states, worst rel. error vs stable_sim_circle.py {worst:.2e}")
    check(worst < 1e-4, "Kanayama law differs from the simulation")
    # theta_e is wrapped in the firmware (report): 2 pi offset must not matter
    _, a = run("kan", "0.1 0.1 0.5 0.2 0.3 0 0 0.2\n0.1 0.1 6.78318531 0.2 0.3 0 0 0.2")
    a, b = (list(map(float, x.split())) for x in a.split("\n")[:2])
    check(max(abs(p - q) for p, q in zip(a, b)) < 1e-4, "theta_e not wrapped")


def test_pose():
    rng = random.Random(2)
    rows = []
    for _ in range(300):
        thr = rng.uniform(-3, 3)
        ang = rng.uniform(-math.pi, math.pi)
        d = rng.uniform(0.02, 0.5)
        # keep alpha away from the +-pi wrap, where the law is discontinuous
        while True:
            thc = thr + rng.uniform(-1.4, 1.4)
            phi = math.atan2(math.sin(ang), math.cos(ang))
            if abs((thc - thr) - phi) < math.pi:
                break
        rows.append((0.5, 0.5, thr, 0.5 + d * math.cos(thr + ang), 0.5 + d * math.sin(thr + ang), thc))
    _, out = run("pose", "\n".join(" ".join(f"{v:.7f}" for v in r) for r in rows))
    worst = 0
    for r, line in zip(rows, out.split("\n")):
        v, w, _ = line.split()
        pv, pw = pose_py(*r)
        worst = max(worst, abs(float(v) - pv), abs(float(w) - pw))
    print(f"pose stabilization: 300 random states, worst abs. error vs pose_sim.py {worst:.2e}")
    check(worst < 1e-4, "pose law differs from the simulation")


def test_spline():
    Spline = hermite_class()
    code, out = run("spline")
    check(code == 0, "spline run failed")
    segs, cur = {}, None
    for line in out.split("\n"):
        f = line.split()
        if not f:
            continue
        if f[0] == "seg":
            cur = f[1]
            segs[cur] = {"rev": int(f[2]), "par": list(map(float, f[3:])), "ref": []}
        elif f[0] == "ref":
            segs[cur]["ref"].append(list(map(float, f[1:])))
    for name, s in segs.items():
        p0x, p0y, m0x, m0y, p1x, p1y, m1x, m1y, dt = s["par"]
        sp = Spline()
        sp.fit(np.array([p0x, p0y]), np.array([p1x, p1y]), np.array([m0x, m0y]),
               np.array([m1x, m1y]), 0.0, dt)
        worst = 0
        for t, x, y, th, v, w, rev in s["ref"]:
            p = sp.interpolate(t).ravel()
            vel = sp.velocity(t).ravel()
            acc = sp.acceleration(t).ravel()
            vr = math.hypot(*vel)
            thr = math.atan2(vel[1], vel[0])
            wr = (vel[0] * acc[1] - vel[1] * acc[0]) / (vel @ vel)
            wr = max(-3.0, min(3.0, wr))      # TRAJ_OMEGA_MAX
            worst = max(worst, abs(x - p[0]), abs(y - p[1]), abs(v - vr),
                        abs(wrap(th - thr)), abs(w - wr) * 0.1)
            check(v > 0, f"{name}: v_r must stay > 0")
            check(int(rev) == s["rev"], f"{name}: reverse flag")
        print(f"spline {name}: {len(s['ref'])} samples, dt {dt:.2f} s, reverse {s['rev']}, "
              f"worst error vs interpolate_computation.py {worst:.2e}")
        check(worst < 1e-4, f"spline {name} differs from the simulation")
    rev = segs["rev"]
    check(rev["rev"] == 1, "reverse segment not flagged")
    # virtual robot: start heading theta + pi = pi, end heading theta_{k+1} + pi
    m0 = rev["par"][2:4]
    m1 = rev["par"][6:8]
    check(m0[0] < 0 and abs(m0[1]) < 1e-6, "reverse start tangent must point backwards")
    check(abs(m1[0] + 0.1) < 1e-6, "reverse end tangent = v_{k+1} (cos, sin) theta_{k+1}")


def test_proto():
    code, out = run("proto")
    print(out.strip())
    check(code == 0, "protocol codec tests failed")
    rows = [(1, 1, 2, 0.5, -0.25, 1.5, -0.1, 0, 0, 0, 0), (65535, 3, 1, 1e-3, 2, -3, 4, 5, 6, 7, 8)]
    _, out = run("frame", "\n".join(" ".join(map(str, r)) for r in rows))
    for r, hx in zip(rows, out.split()):
        f = bytes.fromhex(hx)
        ref = struct.pack("<BBHB8fB", 0xAA, 0x55, r[0], r[1], *r[3:], r[2])
        crc = binascii.crc_hqx(ref[2:38], 0xFFFF)     # CRC-16/CCITT-FALSE
        check(len(f) == 40 and f[:38] == ref and struct.unpack("<H", f[38:])[0] == crc,
              f"frame {r[:3]} differs from the Python encoding")
    print("frame layout: matches struct.pack('<BBHB8fB') + crc_hqx(ID..ACK, 0xFFFF)")


def test_sim():
    code, out = run("sim")
    print(out.strip())
    check(code == 0, "closed loop checks failed")


if __name__ == "__main__":
    build()
    for t in (test_kanayama, test_pose, test_spline, test_proto, test_sim):
        print(f"--- {t.__name__}")
        t()
    print("ALL PASSED" if failures == 0 else f"{failures} FAILURES")
    sys.exit(1 if failures else 0)
