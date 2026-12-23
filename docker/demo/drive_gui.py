#!/usr/bin/env python3
"""Presses the buttons of the authors' multi_tello_ui.py in the order of the NTU formation flight (Xvfb display)."""
import json
import os
import sys
import time
import tkinter

import rospkg
import rospy
from PIL import ImageGrab

sys.path.insert(0, os.path.join(rospkg.RosPack().get_path("tello_ros"), "scripts"))
from multi_tello_ui import MultiTelloUI  # noqa: E402  (authors' GUI)

LETTERS = {"0": "N", "1": "T", "2": "U"}
OUT = os.environ["DEMO_OUT"]
# Start points read from Fig. 3b of the paper; the ones in the published GUI make T and U overlap.
FIGURE3_STARTS = {"0": (-0.65, 1.75), "1": (0.43, 0.60), "2": (0.37, -0.13)}


class Pilot:
    """A list of (button to press, condition to wait for, time limit) handled by the Tk event loop."""

    def __init__(self, root, gui):
        self.root, self.gui = root, gui
        self.events, self.reached = [], {}
        self.steps = [
            ("connect", lambda: None, self.connected, 60),
            ("takeoff", gui.batch_takeoff_btn.invoke, lambda: self.altitude(0.7) and self.elapsed() > 6, 30),
            ("slam_on", gui.batch_slam_btn.invoke, lambda: self.elapsed() > 2, 10),
            ("original_position", gui.batch_original_position_btn.invoke, self.at_original, 60),
            ("letters", self.start_letters, self.letters_done, 180),
            ("land", gui.batch_land_btn.invoke, lambda: not self.altitude(0.05, any) and self.elapsed() > 3, 20),
        ]
        self.start = None
        self.since = None

    def elapsed(self):
        return time.time() - self.start

    def altitude(self, limit, combine=all):
        return combine(d["data"]["altitude"] > limit for d in self.gui.drones.values())

    def connected(self):
        return self.elapsed() > 3 and all(
            d["data"]["has_position_data"] and d["data"]["battery"] > 0
            and all(p.get_num_connections() > 0 for k, p in d["publishers"].items() if k != "emergency")
            for d in self.gui.drones.values())

    def at_original(self):
        near = all(
            max(abs(getattr(d["data"]["real_world_pos"], axis) - self.gui.initial_positions[i][axis])
                for axis in "xyz") < 0.15
            for i, d in self.gui.drones.items())
        self.since = (self.since or time.time()) if near else None
        return self.since is not None and time.time() - self.since > 2

    def start_letters(self):
        for i, drone in self.gui.drones.items():
            drone["widgets"]["trajectory"].set(LETTERS[i])
        self.gui.batch_start_trajectory_btn.invoke()

    def letters_done(self):
        for i, drone in self.gui.drones.items():
            left = drone["data"]["current_trajectory"]
            if left is not None:
                self.reached[i] = 6 - len(left)
        if self.elapsed() > 15 and not os.path.exists(os.path.join(OUT, "gui.png")):
            ImageGrab.grab(xdisplay=os.environ["DISPLAY"]).save(os.path.join(OUT, "gui.png"))
        return not any(d["data"]["trajectory_active"] for d in self.gui.drones.values())

    def tick(self):
        name, press, done, limit = self.steps[0]
        if self.start is None:
            self.start = time.time()
            self.events.append({"step": name, "start": self.start})
            press()
        ok = done()
        if ok or self.elapsed() > limit:
            self.events[-1].update(end=time.time(), ok=bool(ok))
            print(f"[pilot] {name}: {'done' if ok else 'TIME LIMIT'} after {self.elapsed():.1f} s", flush=True)
            if name == "letters" and not ok:
                self.gui.batch_stop_trajectory_btn.invoke()
            self.steps.pop(0)
            self.start = None
        if self.steps:
            self.root.after(100, self.tick)
        else:
            self.root.quit()


def main():
    root = tkinter.Tk()
    gui = MultiTelloUI(root)
    for drone_id in LETTERS:
        gui.add_drone(drone_id)
    if os.environ.get("SCENARIO") == "figure3":
        for drone_id, (x, y) in FIGURE3_STARTS.items():
            gui.initial_positions[drone_id].update(x=x, y=y)
    pilot = Pilot(root, gui)
    root.after(500, pilot.tick)
    root.mainloop()
    with open(os.path.join(OUT, "pilot.json"), "w", encoding="ascii") as stream:
        json.dump({"events": pilot.events, "reached": pilot.reached}, stream, indent=1)
    rospy.signal_shutdown("done")


if __name__ == "__main__":
    main()
