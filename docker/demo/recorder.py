#!/usr/bin/env python3
"""Records what the authors' nodes publish, and the true poses, to CSV/JSON files (not the authors' code)."""
import csv
import json
import os
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32MultiArray

DRONES = (0, 1, 2)


class Recorder:
    def __init__(self):
        rospy.init_node("recorder")
        self.out = rospy.get_param("~out")
        self.file = open(os.path.join(self.out, "record.csv"), "w", newline="", encoding="ascii")
        self.csv = csv.writer(self.file)
        self.csv.writerow(["t", "kind", "drone", "x", "y", "z", "extra"])
        self.paths = {}
        self.lock = threading.Lock()  # one callback thread per topic
        for i in DRONES:
            self.listen(f"/standin/tello{i}/truth", PoseStamped, self.on_pose, ("truth", i))
            self.listen(f"/exp{i}/AirSLAM/frame_pose", PoseStamped, self.on_pose, ("slam", i))
            self.listen(f"/tello{i}/real_world_pos", PoseStamped, self.on_pose, ("estimate", i))
            self.listen(f"/tello{i}/cmd_vel", Twist, self.on_twist, ("cmd_vel", i))
            self.listen(f"/standin/tello{i}/rc_received", Int32MultiArray, self.on_rc, ("rc_received", i))
            self.listen(f"/tello{i}/altitude", Float32, self.on_altitude, ("altitude", i))
            self.listen(f"/tello{i}/camera/image_raw", Image, self.on_image, ("image", i))
            self.listen(f"/tello{i}/path", Path, self.on_path, i)
        rospy.on_shutdown(self.close)

    @staticmethod
    def listen(topic, kind, callback, key):
        rospy.Subscriber(topic, kind, callback, callback_args=key, queue_size=100, buff_size=2 ** 24)

    def write(self, key, values, extra=""):
        row = [f"{rospy.get_time():.4f}", *key, *(f"{v:.4f}" for v in values), extra]
        with self.lock:
            if not self.file.closed:
                self.csv.writerow(row)

    def on_pose(self, msg, key):
        p = msg.pose.position
        yaw = 2 * np.degrees(np.arctan2(msg.pose.orientation.z, msg.pose.orientation.w))
        self.write(key, (p.x, p.y, p.z), f"{(yaw + 180) % 360 - 180:.2f}")

    def on_twist(self, msg, key):
        self.write(key, (msg.linear.x, msg.linear.y, msg.linear.z), f"{msg.angular.z:.4f}")

    def on_rc(self, msg, key):
        count, right, forward, up, turn = msg.data
        self.write(key, (forward, right, up), f"{turn} {count}")

    def on_altitude(self, msg, key):
        self.write(key, (0.0, 0.0, msg.data))

    def on_image(self, msg, key):
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[::40, ::40]
        self.write(key, pixels.reshape(-1, 3).mean(axis=0), f"{msg.width}x{msg.height}")

    def on_path(self, msg, drone):
        self.paths[drone] = {"t": rospy.get_time(),
                             "points": [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses]}
        with open(os.path.join(self.out, "paths.json"), "w", encoding="ascii") as stream:
            json.dump(self.paths, stream)

    def close(self):
        with self.lock:
            self.file.close()


if __name__ == "__main__":
    Recorder()
    rospy.spin()
