#!/usr/bin/env python3
"""Minimal swarm server: stores robot states and the target of each robot.

  POST /robot/<mac>    state as JSON        -> "<cmd> <x> <y> <theta> <v>"
  PUT  /target/<mac>   "<cmd> x y theta v"  set the target of one robot
  PUT  /formation      "cx cy R"            circle formation of all known robots
  PUT  /obstacles      "x1 y1 x2 y2 ..."    static obstacles (empty body: none)
  GET  /robots                              all states, targets, obstacles as JSON
  GET  /                                    web GUI (gui.html): map, targets, obstacles

cmd: 0 idle, 1 go to point exact, 2 go to point fast, 3 stabilize at point,
4 formation: x y theta is the robot's goal, the ESP32 runs the potential field
  itself; the answer then ends with "<n> <x1> <y1> ... <xn> <yn>", the last
  positions of the other robots and the static obstacles (report, "Trường thế").
"""

import argparse
import json
import math
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

IDLE = (0, 0.0, 0.0, 0.0, 0.0)
FORMATION = 4
GUI = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gui.html")
STATE_MAX_AGE = 1.0     # s, older robot states are not sent as neighbours
MAX_NEIGHBOURS = 12     # ROBOT_MAX_NEIGHBOURS of the ESP32
states = {}
obstacles = []          # [(x, y)], sent as fixed neighbours
targets = {}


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
        target = targets.get(robot, IDLE)
        answer = " ".join(map(str, target))
        if target[0] == FORMATION:
            now = time.time()
            others = [(s["x"], s["y"]) for r, s in states.items()
                      if r != robot and now - s["time"] < STATE_MAX_AGE]
            others = (obstacles + others)[:MAX_NEIGHBOURS]
            answer += f" {len(others)} " + " ".join(f"{x} {y}" for x, y in others)
        self._reply(200, answer)

    def do_PUT(self):
        body = self._body()
        if self.path == "/formation":
            return self._formation(body)
        if self.path == "/obstacles":
            return self._obstacles(body)
        robot = self._robot("/target/")
        if not robot:
            return self._reply(404)
        try:
            cmd, *pose = body.split()
            cmd, pose = int(cmd), [float(v) for v in pose]
            if cmd not in range(5) or len(pose) != 4 or not all(map(math.isfinite, pose)):
                raise ValueError
        except ValueError:
            return self._reply(400)
        targets[robot] = (cmd, *pose)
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
            targets[robot] = (FORMATION, cx + radius * math.cos(a), cy + radius * math.sin(a), 0.0, 0.0)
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
