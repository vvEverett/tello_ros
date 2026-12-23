#!/usr/bin/env python3
"""Stand-in for AirSLAM relocalization (not the authors' code).

Publishes the true pose of each fake drone on /exp<ID>/AirSLAM/frame_pose at the paper's rate (10.8 Hz), with Gaussian
noise whose 3D rms equals the paper's APE (Table III), 1 deg of yaw noise, and a delay of 0.27 s (174.5 ms of video
latency, Table II, plus one relocalization period). The true pose is also published for the recorder.
"""
import collections
import json
import math
import random
import socket

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Int32MultiArray
from tf.transformations import quaternion_from_euler

RATE = 10.8
DELAY = 0.27
APE = {0: 0.0234, 1: 0.0255, 2: 0.0387}
YAW_NOISE_DEG = 1.0
DROP_AFTER = 12.0
DROP_LENGTH = 3.0


def make_pose(stamp, position, yaw_deg):
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.from_sec(stamp)
    msg.header.frame_id = "map"
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = position
    quaternion = quaternion_from_euler(0, 0, math.radians(yaw_deg))
    (msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w) = quaternion
    return msg


class StandInSlam:
    def __init__(self):
        rospy.init_node("standin_slam")
        self.scenario = rospy.get_param("~scenario", "nominal")
        self.rng = random.Random(rospy.get_param("~seed", 1))
        self.history = {i: collections.deque(maxlen=100) for i in APE}
        self.next_pose = dict.fromkeys(APE, 0.0)
        self.letter_start = None
        self.dropped = False
        self.pose_pubs = {i: rospy.Publisher(f"/exp{i}/AirSLAM/frame_pose", PoseStamped, queue_size=1) for i in APE}
        self.truth_pubs = {i: rospy.Publisher(f"/standin/tello{i}/truth", PoseStamped, queue_size=50) for i in APE}
        self.rc_pubs = {i: rospy.Publisher(f"/standin/tello{i}/rc_received", Int32MultiArray, queue_size=50) for i in APE}
        rospy.Subscriber("/tello1/path", Path, self.on_path)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 9990))
        self.sock.settimeout(0.5)

    def on_path(self, _):
        self.letter_start = rospy.get_time()

    def lost(self, drone, now):
        if drone != 1:
            return False
        if self.scenario == "no_pose":
            return True
        if self.scenario != "dropout" or self.letter_start is None:
            return False
        active = DROP_AFTER <= now - self.letter_start < DROP_AFTER + DROP_LENGTH
        if active and not self.dropped:
            self.dropped = True
            rospy.loginfo("stand-in SLAM: poses of drone 1 stopped")
        return active

    def run(self):
        while not rospy.is_shutdown():
            try:
                sample = json.loads(self.sock.recv(1024).decode())
            except socket.timeout:
                continue
            drone, now = sample["id"], rospy.get_time()
            self.truth_pubs[drone].publish(make_pose(sample["t"], sample["p"], sample["yaw"]))
            self.rc_pubs[drone].publish(Int32MultiArray(data=sample["rc"]))
            self.history[drone].append(sample)
            # The schedule keeps the average at 10.8 Hz although samples come every 40 ms.
            if now < self.next_pose[drone]:
                continue
            old = [s for s in self.history[drone] if s["t"] <= now - DELAY]
            if not old or self.lost(drone, now):
                continue
            self.next_pose[drone] = max(self.next_pose[drone] + 1.0 / RATE, now - 1.0 / RATE)
            sigma = APE[drone] / math.sqrt(3)
            noisy = [v + self.rng.gauss(0, sigma) for v in old[-1]["p"]]
            yaw = old[-1]["yaw"] + self.rng.gauss(0, YAW_NOISE_DEG)
            self.pose_pubs[drone].publish(make_pose(old[-1]["t"], noisy, yaw))


if __name__ == "__main__":
    try:
        StandInSlam().run()
    except rospy.ROSInterruptException:
        pass
