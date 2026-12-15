#!/usr/bin/env python3
"""Minimal swarm server: stores robot states and the target of each robot.

  POST /robot/<mac>    state as JSON        -> "0" or "1 x y theta n x1 y1 ..."
  PUT  /target/<mac>   "x y theta"          final goal of one robot
                       "stop"               stand still
  PUT  /formation      "[shape] cx cy R [rot]"  goals on a shape for all live robots:
                       circle (default), triangle, square, hexagon or line,
                       centre (cx, cy), circumradius R, rotation rot in degrees
  PUT  /obstacles      "x1 y1 x2 y2 ..."    static obstacles (empty body: none)
  GET  /robots                              all states, targets, obstacles as JSON
  GET  /shape?shape=square&n=4&r=0.2&rot=0  the shape's goals and outline around
                                            (0, 0), for the GUI preview
  GET  /                                    web GUI (gui.html): map, targets, obstacles

The server only knows each robot's final goal. The answer to a robot is "0"
(stand still) or "1 <x> <y> <theta> <n> <x1> <y1> ... <xn> <yn>": the goal,
then the last positions of the other robots and the static obstacles. The
ESP32 runs the potential field (report, "Trường thế") and chooses the motion
commands for the STM32 itself (go to point fast, stabilize at point).
"""

import argparse
import itertools
import json
import math
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

GUI = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gui.html")
STATE_MAX_AGE = 1.0     # s, older robot states are not sent as neighbours
MAX_NEIGHBOURS = 12     # ROBOT_MAX_NEIGHBOURS of the ESP32
FORMATION_MAX_AGE = 5.0  # s, robots with an older state are left out of a formation
states = {}
targets = {}            # mac -> (x, y, theta) final goal; absent: stand still
obstacles = []          # [(x, y)], sent as fixed neighbours


# Formation shapes, as in swarm_simulation/formation.py: n goals evenly spaced
# (by arc length) along the outline around (0, 0), r the circumradius, the
# first goal on the first corner. Line: n goals from -r to r on the x axis.
def polygon(n, corners):
    """n points evenly spaced along the closed polygon, the first on corners[0]"""
    segs = list(zip(corners, corners[1:] + corners[:1]))
    lengths = [math.dist(a, b) for a, b in segs]
    pts, k, start = [], 0, 0.0          # start: arc length where segment k starts
    for i in range(n):
        s = i * sum(lengths) / n
        while k < len(segs) - 1 and s >= start + lengths[k] - 1e-12:
            start += lengths[k]
            k += 1
        (ax, ay), (bx, by) = segs[k]
        a = (s - start) / lengths[k]
        pts.append((ax + a * (bx - ax), ay + a * (by - ay)))
    return pts


def regular(sides, start_deg):
    def shape(n, r):
        a = [math.radians(start_deg + 360 / sides * i) for i in range(sides)]
        return polygon(n, [(r * math.cos(t), r * math.sin(t)) for t in a])
    return shape


SHAPES = {
    "circle": lambda n, r: [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n))
                            for k in range(n)],
    "triangle": regular(3, 210),        # flat bottom, from the bottom-left corner
    "square": regular(4, 225),          # axis aligned, from the bottom-left corner
    "hexagon": regular(6, 240),         # flat bottom, from the bottom-left corner
    "line": lambda n, r: [(r * (2 * k / (n - 1) - 1) if n > 1 else 0.0, 0.0) for k in range(n)],
}


def shape_points(shape, n, r, rot):
    """n goals of the shape around (0, 0), rotated by rot (rad)"""
    c, s = math.cos(rot), math.sin(rot)
    return [(c * x - s * y, s * x + c * y) for x, y in SHAPES[shape](n, r)] if n > 0 else []


def assign(starts, goals):
    """Index of the goal of each start, least total distance: every
    permutation up to 7 robots, nearest pair first above. With the least
    total distance no two straight paths cross."""
    n = len(starts)
    cost = [[math.dist(p, g) for g in goals] for p in starts]
    if n <= 7:
        return list(min(itertools.permutations(range(n)),
                        key=lambda perm: sum(cost[i][perm[i]] for i in range(n))))
    match, used = [None] * n, set()
    for _, i, k in sorted((cost[i][k], i, k) for i in range(n) for k in range(n)):
        if match[i] is None and k not in used:
            match[i] = k
            used.add(k)
    return match


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"  # keep-alive
    wbufsize = -1  # send headers and body together
    disable_nagle_algorithm = True

    def _body(self):
        return self.rfile.read(int(self.headers.get("Content-Length", 0)))

    def _reply(self, code, text="", kind="text/plain"):
        data = text.encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _robot(self, prefix):
        return self.path[len(prefix):] if self.path.startswith(prefix) else ""

    def do_POST(self):
        body, robot = self._body(), self._robot("/robot/")
        if not robot:
            return self._reply(404)
        try:
            state = json.loads(body)
        except ValueError:
            return self._reply(400)
        states[robot] = dict(state, time=time.time())
        goal = targets.get(robot)
        if goal is None:
            return self._reply(200, "0")
        now = time.time()
        others = [(s["x"], s["y"]) for r, s in states.items()
                  if r != robot and now - s["time"] < STATE_MAX_AGE]
        others = (obstacles + others)[:MAX_NEIGHBOURS]
        answer = "1 " + " ".join(map(str, goal))
        answer += f" {len(others)} " + " ".join(f"{x} {y}" for x, y in others)
        self._reply(200, answer.strip())

    def do_PUT(self):
        body = self._body()
        if self.path == "/formation":
            return self._formation(body)
        if self.path == "/obstacles":
            return self._obstacles(body)
        robot = self._robot("/target/")
        if not robot:
            return self._reply(404)
        text = body.decode(errors="replace").strip()
        if text.lower() == "stop":
            targets.pop(robot, None)
            return self._reply(200)
        try:
            goal = tuple(float(v) for v in text.split())
            if len(goal) != 3 or not all(map(math.isfinite, goal)):
                raise ValueError
        except ValueError:
            return self._reply(400, 'expected "x y theta" or "stop"')
        targets[robot] = goal
        self._reply(200)

    def _obstacles(self, body):
        try:
            v = [float(t) for t in body.split()]
            if len(v) % 2 or len(v) > 2 * MAX_NEIGHBOURS or not all(map(math.isfinite, v)):
                raise ValueError
        except ValueError:
            return self._reply(400)
        obstacles[:] = list(zip(v[::2], v[1::2]))
        print(f"{time.strftime('%H:%M:%S')} obstacles: {obstacles}", flush=True)
        self._reply(200, f"{len(obstacles)} obstacles")

    def _formation(self, body):
        """Goals on a shape for every live robot, heading = the shape's rotation"""
        words = body.decode(errors="replace").split()
        shape = words.pop(0) if words and words[0] in SHAPES else "circle"
        try:
            cx, cy, radius, *rot = map(float, words)
            if len(rot) > 1 or radius <= 0 or not all(map(math.isfinite, [cx, cy, radius, *rot])):
                raise ValueError
        except ValueError:
            return self._reply(400, f'expected "[{"|".join(SHAPES)}] cx cy R [rot_deg]"')
        rot = math.remainder(math.radians(rot[0]), 2 * math.pi) if rot else 0.0
        now = time.time()
        robots = sorted(r for r, s in states.items() if now - s["time"] < FORMATION_MAX_AGE)
        if not robots:
            return self._reply(400, "no robot reported in the last "
                               f"{FORMATION_MAX_AGE:g} s")
        goals = [(cx + x, cy + y) for x, y in shape_points(shape, len(robots), radius, rot)]
        match = assign([(states[r]["x"], states[r]["y"]) for r in robots], goals)
        for robot, k in zip(robots, match):
            targets[robot] = (goals[k][0], goals[k][1], rot)
        print(f"{time.strftime('%H:%M:%S')} {shape} at ({cx:.3f}, {cy:.3f}), R {radius:g} m, "
              f"{math.degrees(rot):g} deg: {len(robots)} robots", flush=True)
        self._reply(200, f"{shape}: {len(robots)} robots")

    def _shape(self, query):
        q = {k: v[-1] for k, v in parse_qs(query).items()}
        try:
            shape, n, radius = q.get("shape", "circle"), int(q.get("n", 0)), float(q["r"])
            rot = math.radians(float(q.get("rot", 0)))
            if shape not in SHAPES or not 0 <= n <= 64 or not 0 < radius < 100 \
                    or not math.isfinite(rot):
                raise ValueError
        except (KeyError, ValueError):
            return self._reply(400)
        self._reply(200, json.dumps({
            "goals": shape_points(shape, n, radius, rot),
            "outline": shape_points(shape, 120, radius, rot)}), "application/json")

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path in ("/", "/gui"):
            with open(GUI, encoding="utf-8") as f:
                return self._reply(200, f.read(), "text/html; charset=utf-8")
        if url.path == "/shape":
            return self._shape(url.query)
        if url.path != "/robots":
            return self._reply(404)
        self._reply(200, json.dumps({"states": states, "targets": targets,
                                     "obstacles": obstacles}),
                    "application/json")

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()
    print(f"swarm server on {args.host}:{args.port}, GUI at http://localhost:{args.port}/")
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()
