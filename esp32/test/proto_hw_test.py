#!/usr/bin/env python3
"""Hardware protocol test (report, "Kiểm thử giao thức", table tab:proto_test).

The ESP32 runs the test firmware (CONFIG_SWARM_PROTO_TEST, main/proto_test.c)
and talks to the real STM32 firmware over UART. This script:
  - resets the ESP32 over USB and follows its log,
  - at every "@@PAUSE <tag>" reads the STM32 counters over SWD (ST-LINK,
    st-util + gdb): protocol_good, protocol_dup, protocol_bad_crc,
    protocol_nack and g_goal; for "T5_hold*" it sets protocol_test_hold = 1,
  - checks the counter changes of each test against its "@@EXPECT" line,
  - writes a summary (and the full log) next to --out.

Usage (ESP-IDF python, pyserial):
  python test/proto_hw_test.py --elf ../stm32/build/Release/STM32_Swarm_Robot.elf
"""

import argparse
import re
import subprocess
import sys
import time

import serial

COUNTERS = ["protocol_good", "protocol_dup", "protocol_bad_crc", "protocol_nack"]


class Stm32:
    """Read / write STM32 globals over SWD. The release ELF has symbols but no
    types, hence the casts. Every access halts the core for a moment; st-util must run with
    --no-reset, else each gdb connection resets the STM32 (counters lost)."""

    def __init__(self, elf, gdb, port):
        self.elf, self.gdb, self.port = elf, gdb, port
        self.server = subprocess.Popen(["st-util", "--no-reset", "-p", str(port)],
                                       stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL)
        time.sleep(1.5)

    def _gdb(self, cmds):
        args = [self.gdb, "-batch", "-nx", self.elf,
                "-ex", f"target extended-remote :{self.port}"]
        for c in cmds:
            args += ["-ex", c]
        args += ["-ex", "detach"]
        out = subprocess.run(args, capture_output=True, text=True, timeout=30).stdout
        return re.findall(r"^\$\d+ = (.+)$", out, re.M)

    def read(self):
        cmds = [f"p *(unsigned int*)&{c}" for c in COUNTERS]
        cmds += ["p *(unsigned char*)&g_goal", "p *(float*)((char*)&g_goal + 4)"]
        vals = self._gdb(cmds)
        if len(vals) != len(cmds):
            raise RuntimeError(f"gdb read failed: {vals}")
        d = {c: int(v) for c, v in zip(COUNTERS, vals[:4])}
        d["goal_cmd"] = int(vals[4].split()[0])
        d["goal_x"] = float(vals[5])
        return d

    def set_hold(self):
        self._gdb(["set var *(unsigned char*)&protocol_test_hold = 1",
                   "p *(unsigned char*)&protocol_test_hold"])

    def close(self):
        self.server.terminate()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--elf", required=True)
    ap.add_argument("--gdb", default="arm-none-eabi-gdb")
    ap.add_argument("--gdb-port", type=int, default=4242)
    ap.add_argument("--out", default="proto_hw_test")
    ap.add_argument("--timeout", type=float, default=300)
    a = ap.parse_args()

    stm = Stm32(a.elf, a.gdb, a.gdb_port)
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = a.port, 115200, 0.1
    ser.dtr = ser.rts = False
    ser.open()
    ser.rts = True             # reset the ESP32 (EN), boot from flash
    time.sleep(0.1)
    ser.rts = False

    log = open(a.out + ".log", "w")
    snap, results, expects, checks, cases = {}, {}, {}, {}, []
    buf, t_end = b"", time.time() + a.timeout
    try:
        while time.time() < t_end:
            buf += ser.read(4096)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").rstrip()
                log.write(line + "\n")
                if not line.startswith("@@"):
                    continue
                print(line, flush=True)
                if line.startswith("@@RESULT"):
                    results[line.split()[1]] = line
                elif line.startswith("@@CASE"):
                    cases.append(line)
                elif line.startswith("@@EXPECT"):
                    t = line.split()[1]
                    expects[t] = dict(kv.split("=") for kv in line.split()[2:])
                elif line.startswith("@@PAUSE"):
                    tag = line.split()[1]
                    if tag.startswith("T5_hold"):
                        stm.set_hold()
                    else:
                        snap[tag] = stm.read()
                        print("   stm32:", snap[tag], flush=True)
                    ser.write(b"g")
                elif line.startswith("@@DONE"):
                    t_end = 0
    finally:
        ser.close()
        stm.close()

    # counter changes of each test vs. its expectation
    names = {"good": "protocol_good", "dup": "protocol_dup",
             "bad_crc": "protocol_bad_crc", "nack": "protocol_nack"}
    for t, exp in expects.items():
        b = snap.get(f"{t}_begin")
        e = snap.get(f"{t}_end") or snap.get(f"{t}_end_keep")
        if not (b and e):
            checks[t] = (False, "missing snapshot")
            continue
        bad = []
        for k, v in exp.items():
            if k == "goal_x":
                if abs(e["goal_x"] - float(v)) > 1e-6:
                    bad.append(f"goal_x {e['goal_x']} != {v}")
                continue
            d = e[names[k]] - b[names[k]]
            if d != int(v):
                bad.append(f"{k} {d} != {v}")
        checks[t] = (not bad, "; ".join(bad) or "counters as expected")

    with open(a.out + ".txt", "w") as f:
        def out(s=""):
            print(s)
            f.write(s + "\n")
        out("==== protocol hardware test summary ====")
        ok_all = True
        for t in ["T1", "T2", "T3", "T4", "T5", "T6"]:
            r = results.get(t, f"@@RESULT {t} MISSING")
            esp_ok = " PASS " in r
            stm_ok, why = checks.get(t, (True, "no STM32 counter check"))
            ok_all &= esp_ok and stm_ok
            out(f"{t}: {'PASS' if esp_ok and stm_ok else 'FAIL'}")
            out(f"   ESP32 : {r[len('@@RESULT '):]}")
            out(f"   STM32 : {why}")
        bad_cases = [c for c in cases if " BAD " in c]
        out(f"cases flagged: {len(bad_cases)}")
        for c in bad_cases:
            out("   " + c)
        out("ALL PASSED" if ok_all else "SOME FAILED")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
