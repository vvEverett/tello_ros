#!/usr/bin/env python3
"""Fake Tello (stand-in, not the authors' code): UDP text SDK, state packets, H.264 video, simple motion model.

SDK: commands on UDP 8889, state on 8890, raw H.264 video. The video goes straight to the port that the authors
obtain with an iptables REDIRECT on the control computer (NETWORK_SETUP.md).
Motion model (assumptions): rc +-100 = +-1 m/s with a 0.3 s first-order lag; yaw 0.475 deg/s per unit (comment in
tello_slam_control.py: 0.2 -> 360 deg in 38 s); command delay 26 ms (paper, Table I); slowly varying drift, 0.03 m/s rms.
Frame: rc right = body x, rc forward = body y, positive rc yaw = clockwise (the convention of tello_slam_control.py).
"""
import argparse
import collections
import json
import math
import random
import select
import socket
import subprocess
import time

DT = 0.02
RC_TO_MPS = 0.01
RC_TO_DEGPS = 0.475
LAG = 0.3
COMMAND_DELAY = 0.026
DRIFT_RMS = 0.03
DRIFT_TAU = 5.0
HOVER_HEIGHT = 0.8
CLIMB = 0.4
AUTOLAND = 15.0


class FakeTello:
    def __init__(self, args):
        self.args = args
        self.rng = random.Random(100 * args.seed + args.id)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 8889))
        self.pos = [args.x, args.y, 0.0]
        self.yaw = args.yaw
        self.vel = [0.0, 0.0, 0.0]
        self.yaw_rate = 0.0
        self.drift = [0.0, 0.0, 0.0]
        self.rc = (0, 0, 0, 0)
        self.queue = collections.deque()
        self.received = (0, 0, 0, 0, 0)     # number of rc commands and the last one, for the recorder
        self.mode = "ground"
        self.client = None
        self.video = None
        self.flight_time = 0.0
        self.last_command = time.time()

    def reply(self, text):
        self.sock.sendto(text.encode(), self.client)

    def handle(self, text, address):
        self.client = address
        self.last_command = time.time()
        if text.startswith("rc "):
            values = tuple(max(-100, min(100, int(v))) for v in text.split()[1:5])
            self.queue.append((time.time() + COMMAND_DELAY, values))
            self.received = (self.received[0] + 1, *values)
            return
        print(f"drone {self.args.id}: '{text}' in mode {self.mode}", flush=True)
        if text == "takeoff" and self.mode == "ground":
            self.mode = "takeoff"       # answered when the hover height is reached
        elif text == "land" and self.mode != "ground":
            self.mode = "land"          # answered on the ground
        elif text == "emergency":
            self.mode, self.pos[2] = "ground", 0.0
        elif text == "streamon":
            self.start_video()
            self.reply("ok")
        elif text == "streamoff":
            self.stop_video()
            self.reply("ok")
        elif text == "command":
            self.reply("ok")
        else:
            self.reply("error")

    def start_video(self):
        if self.video is None:
            target = f"udp://{self.client[0]}:{self.args.video_port}?pkt_size=1460"
            self.video = subprocess.Popen(
                ["ffmpeg", "-loglevel", "error", "-re", "-stream_loop", "-1",
                 "-i", f"/opt/fake_video/{self.args.colour}.mp4", "-c", "copy",
                 "-bsf:v", "h264_mp4toannexb,dump_extra", "-f", "h264", target], stdin=subprocess.DEVNULL)

    def stop_video(self):
        if self.video is not None:
            self.video.terminate()
            self.video.wait()
            self.video = None

    def step(self):
        now = time.time()
        while self.queue and self.queue[0][0] <= now:
            self.rc = self.queue.popleft()[1]
        if self.mode == "ground":
            self.vel = [0.0, 0.0, 0.0]
            self.yaw_rate = 0.0
            self.rc = (0, 0, 0, 0)
            return
        self.flight_time += DT
        right, forward, up, turn = self.rc if self.mode == "fly" else (0, 0, 0, 0)
        psi = math.radians(self.yaw)
        target = [
            RC_TO_MPS * (right * math.cos(psi) - forward * math.sin(psi)),
            RC_TO_MPS * (right * math.sin(psi) + forward * math.cos(psi)),
            RC_TO_MPS * up,
        ]
        if self.mode == "takeoff":
            target[2] = CLIMB
        elif self.mode == "land":
            target[2] = -CLIMB
        for i in range(3):
            self.vel[i] += (target[i] - self.vel[i]) * DT / LAG
            self.drift[i] += (-self.drift[i] * DT / DRIFT_TAU
                              + DRIFT_RMS * math.sqrt(2 * DT / DRIFT_TAU) * self.rng.gauss(0, 1))
            self.pos[i] += (self.vel[i] + self.drift[i]) * DT
        self.yaw_rate += (-RC_TO_DEGPS * turn - self.yaw_rate) * DT / LAG
        self.yaw = (self.yaw + self.yaw_rate * DT + 180.0) % 360.0 - 180.0
        if self.mode == "takeoff" and self.pos[2] >= HOVER_HEIGHT:
            self.mode = "fly"
            self.reply("ok")
        elif self.mode == "land" and self.pos[2] <= 0.0:
            self.pos[2], self.mode = 0.0, "ground"
            self.reply("ok")
        elif self.mode == "fly" and now - self.last_command > AUTOLAND:
            print(f"drone {self.args.id}: no command for {AUTOLAND} s, auto-landing", flush=True)
            self.mode = "land"
        self.pos[2] = max(self.pos[2], 0.0)

    def state(self):
        return (f"pitch:0;roll:0;yaw:{-round(self.yaw)};vgx:{round(10 * self.vel[0])};vgy:{round(10 * self.vel[1])};"
                f"vgz:{round(10 * self.vel[2])};templ:60;temph:62;tof:{round(100 * self.pos[2])};"
                f"h:{10 * round(10 * self.pos[2])};bat:{max(20, 90 - int(self.flight_time / 10))};baro:0.0;"
                f"time:{int(self.flight_time)};agx:0.0;agy:0.0;agz:-1000.0;\r\n")

    def run(self):
        truth = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        next_step, tick = time.time(), 0
        while True:
            wait = max(0.0, next_step - time.time())
            if select.select([self.sock], [], [], wait)[0]:
                data, address = self.sock.recvfrom(1024)
                self.handle(data.decode("ascii", "replace").strip(), address)
                continue
            next_step += DT
            tick += 1
            self.step()
            if tick % 2 == 0:
                message = json.dumps({"id": self.args.id, "t": time.time(), "p": self.pos, "yaw": self.yaw,
                                      "mode": self.mode, "rc": self.received})
                truth.sendto(message.encode(), (self.args.truth_host, 9990))
            if self.client and tick % 5 == 0:
                self.sock.sendto(self.state().encode(), (self.client[0], 8890))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--id", type=int, required=True)
    parser.add_argument("--video-port", type=int, required=True)
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--colour", default="red")
    parser.add_argument("--truth-host", required=True)
    parser.add_argument("--seed", type=int, default=1)
    FakeTello(parser.parse_args()).run()
