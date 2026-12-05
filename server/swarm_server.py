#!/usr/bin/env python3
"""Minimal swarm server: stores robot states and the target of each robot.

  POST /robot/<mac>    state as JSON        -> "0" or "1 x y theta n x1 y1 ..."
  PUT  /target/<mac>   "x y theta"          final goal of one robot
                       "stop"               stand still
  PUT  /formation      "cx cy R"            goals on a circle for all known robots
  PUT  /obstacles      "x1 y1 x2 y2 ..."    static obstacles (empty body: none)
  GET  /robots                              all states, targets, obstacles as JSON
  GET  /                                    web GUI (gui.html): map, targets, obstacles

The server only knows each robot's final goal. The answer to a robot is "0"
(stand still) or "1 <x> <y> <theta> <n> <x1> <y1> ... <xn> <yn>": the goal,
then the last positions of the other robots and the static obstacles. The
ESP32 runs the potential field (report, "Trường thế") and chooses the motion
commands for the STM32 itself (go to point fast, stabilize at point).
"""

import argparse
import json
import math
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

GUI = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gui.html")
STATE_MAX_AGE = 1.0     # s, older robot states are not sent as neighbours
MAX_NEIGHBOURS = 12     # ROBOT_MAX_NEIGHBOURS of the ESP32
states = {}
targets = {}            # mac -> (x, y, theta) final goal; absent: stand still
obstacles = []          # [(x, y)], sent as fixed neighbours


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
        """N goals evenly on a circle, theta = 0; robot k (sorted MAC) -> goal k"""
        try:
            cx, cy, radius = map(float, body.split())
        except ValueError:
            return self._reply(400)
        robots = sorted(states)
        for k, robot in enumerate(robots):
            a = 2 * math.pi * k / len(robots)
            targets[robot] = (cx + radius * math.cos(a), cy + radius * math.sin(a), 0.0)
        self._reply(200, f"{len(robots)} robots")

    def do_GET(self):
        if self.path in ("/", "/gui"):
            with open(GUI, encoding="utf-8") as f:
                return self._reply(200, f.read(), "text/html; charset=utf-8")
        if self.path != "/robots":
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
