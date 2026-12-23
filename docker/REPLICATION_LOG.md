---
venue: IROS
year: 2025
repo: vvEverett__tello_ros
url: https://github.com/vvEverett/tello_ros
commit: 5ac7e74
paper: "AirSwarm: Enabling Cost-Effective Multi-UAV Research with COTS drones"
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/demo (ros_side.sh, ntu_headless.launch, fake_tello.py, standin_slam.py, drive_gui.py, recorder.py, evaluate.py)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic (three fake Tello drones and a stand-in pose source, written for this demo; the authors release no recording and no map)
demo: the authors' driver, controllers and GUI fly the N-T-U letters with three fake Tello drones on an isolated docker network; the true tracks are compared with the commanded letters
run_command: docker build --build-arg UID="$(id -u)" -t osrr/vveverett__tello_ros:demo . && docker/run_demo.sh ; SCENARIO=figure3 docker/run_demo.sh
result: partial
result_detail: "authors' ROS nodes run unmodified against stand-in drones and stand-in poses (no AirSLAM, no real flight): all 18 waypoints reached in 7 of 7 runs with poses, cross-track RMSE 3.2 to 7.9 cm; with the GUI's published start points T and U overlap and drones 1 and 2 come within 0.07 to 0.23 m (3 of 4 runs FAIL the 0.20 m criterion); with the start points of Fig. 3b 3 of 3 PASS; no number of the paper's tables is reproduced"
fixes: DJITelloPy fork pinned at its head (the gitlink has no .gitmodules and is too old); av, numpy and pillow pinned for Python 3.8; AirSLAM and rviz removed from the launch file; GUI run under Xvfb; fake drones and pose source written
image_size: 3.32 GB
build_minutes: 1.5
work_minutes: 31
date: "2026-12-23"
---

## Summary
AirSwarm flies several DJI Tello drones from one computer: a ROS driver for many drones, a position controller fed by
visual relocalization (AirSLAM), and a GUI. The paper's main experiment is three drones that trace "NTU".

We have no Tello drones, and the authors publish no recording and no map. So we ran the authors' driver, controllers and
GUI, unmodified, against **fake drones and a fake pose source that we wrote**. This tests the control and communication
software. It does not test localization, and **nothing below is a flight result or reproduces a table of the paper**.

- The software works: three drones connect, stream video, take off, fly the letters and land.
- With the start points in the published GUI, the paths of the letters T and U cross at the same height, and in the
  simulation two drones nearly touch.
- With the start points shown in Fig. 3b of the paper, the same code keeps them more than 0.5 m apart.

**Paper match: certain.** The README names AirSwarm, IROS 2025 and arXiv 2503.06890, whose text we read.

## Repository
| Part | Whose code | Run here |
|---|---|---|
| `multi_tello_node.py`, `tello_slam_control.py` (3 instances), `multi_tello_ui.py` | authors | yes, unmodified |
| DJITelloPy fork, commit 33fb54f | authors' fork | yes, unmodified |
| AirSLAM relocalization (separate repository, CUDA and TensorRT) | authors | **no**, replaced by `standin_slam.py` |
| Tello drones, Wi-Fi, Raspberry Pi bridges with iptables | hardware | **no**, replaced by `fake_tello.py` and a docker network |
| Single-drone node and GUI, keyboard, pictures, waypoints, map-line filter | authors | not run |

**The stand-ins (our assumptions).**
- Fake drone: Tello text SDK and state packets over UDP, H.264 video at 960x720 and 30 fps (a noisy plain colour per
  drone). `rc` 100 means 1 m/s, with a 0.3 s lag; yaw rate from a comment in the authors' controller; 26 ms command delay
  (Table I); random drift of 0.03 m/s. The real response of a Tello was not checked.
- Pose source: the true pose at 10.8 Hz, plus noise of the size of the paper's APE (2.34, 2.55 and 3.87 cm) and 1 deg of
  yaw noise, 0.27 s late (174.5 ms of video latency plus one period).
- Video goes directly to the ports that the authors obtain with iptables on the control computer.

## Steps
1. **Why not the real experiment.** Tables I and II need the radio link; Table III needs drones, motion capture and the
   authors' map. The AirSLAM fork has the camera files of the drones but no map or images of the room. AirSLAM could be
   run on public data, but that would test another paper.
2. **Criterion, written before the first run**: each camera topic shows its own drone at 960x720;
   camera and altitude topics at 8 Hz or more; all 18 waypoints within 180 s, then landing; true cross-track RMSE of
   10 cm or less (the GUI's waypoint tolerance); distance between drones of 0.20 m or more (a Tello is about 0.18 m wide).
   Three nominal runs, one run with lost poses, one negative control. The criterion was never changed.
3. **Build.** `src/DJITelloPy` is a gitlink without `.gitmodules`. It points to 5ca3b98, whose `get_frame_read()` has no
   `port` argument, but the nodes pass one. We cloned the fork as the README says and pinned its head, 33fb54f.
   The README asks for Noetic with Python 3.10.12; Noetic's own Python 3.8 works.
4. **Discarded runs.** The first run ended without a result: our recorder wrote its file from several threads.
   Six more were made while sharing 2.5 CPUs between the four containers. In the first five the containers were short of
   CPU, the drones swung up and down, and all failed. In the two where we could measure it, velocity commands reached the
   drones up to 4.9 and 8.1 s late. We made the stand-ins lighter (video encoded beforehand, fewer true-pose messages) and
   gave the ROS container 2.35 CPUs. Commands then arrive within 0.06 s. The sixth was the first such run: RMSE 5.5 to
   6.9 cm, but FAIL on separation (0.16 m).
5. **Runs of the criterion.** Nominal: 1 PASS, 2 FAIL, all on separation. The run with lost poses also failed on separation.
6. **Cause.** It follows from the constants of `multi_tello_ui.py` alone (`initial_positions`, lines 29-33; letters T and
   U, lines 46-61; default scale 1). "Fly to Original Position" sends the start points as absolute map positions, and each
   letter is a chain of relative steps from the current position, without rotation. Corners at z = 2.2 m (x, y):
   T (-0.60, 0.45), (-0.40, -0.40), (-0.50, 0.10), (-1.60, 0.00); U (0.20, 0.45), (-0.70, 0.45), (-0.70, -0.20),
   (0.30, -0.20). The paths meet at (-0.60, 0.45), (-0.45, -0.20), (-0.44, -0.20) and (-0.70, 0.08). The first is the
   first corner of T. A common shift or rotation of the map does not change this. Below a scale of about 0.75 they no
   longer cross. "Start All Trajectories" starts all letters together and the code has no collision avoidance, so the distance
   between the drones depends on timing. Fig. 3b shows other start points, with the letters side by side: there the
   paths do not cross, and are 0.23 m apart at the closest point.
7. **Extra scenario `figure3`**, added after those failures, with the same criterion: start points read from the plot, N
   (-0.65, 1.75), T (0.43, 0.60), U (0.37, -0.13), written into the GUI's variable at run time. 3 of 3 PASS.

## Result
Tracks are the true tracks of the fake drones. The machine was lightly loaded.

| Run | Waypoints | Cross-track RMSE N / T / U (cm) | Smallest distance (m) | Result |
|---|---|---|---|---|
| nominal, seed 1 | 18/18 | 5.4 / 5.7 / 6.3 | 0.16 | FAIL (separation) |
| nominal, seed 2 | 18/18 | 4.1 / 5.0 / 5.1 | 0.08 | FAIL (separation) |
| nominal, seed 3 | 18/18 | 3.2 / 5.7 / 7.9 | 0.23 | PASS |
| dropout, seed 1 | 18/18 | 5.3 / 5.9 / 6.1 | 0.07 | FAIL (separation) |
| figure3, seed 1 | 18/18 | 5.5 / 5.7 / 6.5 | 0.54 | PASS |
| figure3, seed 2 | 18/18 | 4.5 / 4.9 / 5.8 | 0.73 | PASS |
| figure3, seed 3 | 18/18 | 3.8 / 5.9 / 7.1 | 0.57 | PASS |
| no_pose (negative control) | 12/18 | 4.0 / - / 4.4 | 1.81 | FAIL, as it must |

**Rerun during review** (final image, seeds 4 and 5, not in the table or the counts above): all 18 waypoints reached in 4 of 4 runs, RMSE
2.7 to 6.7 cm. Start points of the GUI: 0.23 m PASS and 0.17 m FAIL. Start points of Fig. 3b: 0.63 and 0.57 m, both PASS.

**Repeated on a second computer** (image built from the branch of the pull request, 2.35 CPUs for the ROS container and 0.3
for each drone; the computer was busy, load average 11 to 26 on 16 hardware threads):

| Run | Waypoints | Cross-track RMSE N / T / U (cm) | Smallest distance (m) | Result |
|---|---|---|---|---|
| nominal, seed 1 | 18/18 | 5.6 / 5.6 / 7.0 | 0.13 | FAIL (separation) |
| nominal, seed 2 | 18/18 | 4.0 / 4.6 / 5.0 | 0.12 | FAIL (separation) |
| figure3, seed 1 | 18/18 | 5.6 / 5.9 / 6.4 | 0.58 | PASS |
| figure3, seed 2 | 18/18 | 4.4 / 5.1 / 4.8 | 0.72 | PASS |
| no_pose, seed 1 (negative control) | 12/18 | 3.3 / - / 5.8 | 1.86 | FAIL, as it must |

**Lost poses.** Drone 1 got no pose for 3.08 s in the middle of its letter. The controller's last non-zero command came
0.99 s after the last pose, the drone hovered, and it then finished the letter. This agrees with the 1 s limit in
`tello_slam_control.py` (line 93), but one run on stand-ins does not prove the paper's claim of resistance to failures.

**Against the paper.**

| Paper | Here |
|---|---|
| APE 2.34 / 2.55 / 3.87 cm (Table III) | not measured; these values are the **input** noise of our pose source |
| Relocalization at 10.8 Hz per drone | not measured; input of our pose source |
| Success rate 99 % | not comparable |
| Control latency 25.9 ms, video latency 174.5 ms (Tables I, II) | not measured; inputs of the stand-ins |

Output of `SCENARIO=figure3`, seed 1:
```
[demo] drone letter waypoints  camera Hz  altitude Hz  tracking RMSE / max (cm)  estimate error RMSE (cm)
[demo]     0      N       6/6       10.0         10.0            5.5 / 10.5                      5.3
[demo]     1      T       6/6       10.0         10.0            5.7 / 10.5                      5.0
[demo]     2      U       6/6       10.0         10.0            6.5 / 11.9                      5.7
[demo] smallest true distance during the letters (m): 0-1: 0.58, 0-2: 1.58, 1-2: 0.54
[demo] stand-ins: fake drones and pose source. These are not flight results of the paper.
[demo] RESULT: PASS
```
"Estimate error" is the injected noise plus the delay, so it says nothing about AirSLAM.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/vvEverett__tello_ros.git
cd vvEverett__tello_ros
docker build --build-arg UID="$(id -u)" -t osrr/vveverett__tello_ros:demo .
docker/run_demo.sh                      # start points of the GUI: usually FAIL (separation)
SCENARIO=figure3 docker/run_demo.sh     # start points of Fig. 3b
SCENARIO=dropout docker/run_demo.sh
SCENARIO=no_pose docker/run_demo.sh     # must FAIL
```
Each run takes 1 to 3 minutes. `SEED=2` changes the noise. `OUT=<existing folder>` keeps the tracks, the node logs and a
picture of the GUI. The script uses the subnet 172.31.90.0/24; set `SUBNET_PREFIX` if it is taken. No GPU is needed.

## Limitations / notes
- **Real drones:** check the start points before using `NTU.launch` with "Fly to Original Position". With the published
  values, T and U cross (step 6). They are positions in the map of the authors, so every user has to set them anyway.
- **CPU:** the ROS container needs about 2.3 CPUs. Below that, `cmd_vel` messages pile up in `multi_tello_node.py` (its
  subscribers have no queue limit) and the drones act on old commands. Seen only here, with our CPU limits. In a small
  test (60 Hz input, a callback of 50 ms, 10 s) the last message was handled 7.3 s late with the default queue and 0.04 s
  late with `queue_size=1`.
- **Rates differ from the documentation:** the README gives 30 Hz for the camera topics, but one 0.1 s timer publishes
  them (`multi_tello_node.py`, line 264; 10.0 Hz measured). The controller is set to 30 Hz (`tello_slam_control.py`,
  line 84), but its timer formula (line 216) gives almost 60 Hz: 58.5 Hz in the first runs, 57 to 58 Hz on the second computer.
  It subtracts the whole time since the last call, which includes the previous wait. The coefficients of the derivative
  filter (lines 291-294) fit a period of (1 - 0.5648) / 12.75 = 34 ms, so at this rate the derivative is about half as large.
- **DJITelloPy:** the README's instruction to clone the fork works and is needed. With `git clone --recursive`,
  `src/DJITelloPy` stays empty (no `.gitmodules`), and the recorded commit 5ca3b98 rejects `get_frame_read(port=...)`.
- **Yaw is slow:** after "Fly to Original Position" (30, -25, -25 deg) the yaw was only 4 to 11 deg from zero when the
  letters began, because our script waits for the position only. In the `no_pose` run, about a minute later, it was still
  9 deg short. The gain is small and small commands are rounded to zero. The letters keep the yaw they start with.
- The motion model is ours. A real Tello may respond faster or slower, and the tracking error would change.
- The nominal, dropout and no_pose runs used the image just before the `figure3` option was added; nothing else changed.
