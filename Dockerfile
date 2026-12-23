# AirSwarm / tello_ros (IROS 2025): headless demo without real drones.
#
# The authors' ROS nodes (this repository) and their DJITelloPy fork fly the "NTU" formation task
# against three FAKE Tello drones. The fake drones and the source of the poses (which replaces AirSLAM)
# are stand-ins written for this demo; they are in docker/demo and are not the authors' code.
#
# Build:
#   docker build --build-arg UID="$(id -u)" -t osrr/vveverett__tello_ros:demo .
# Run (creates an isolated docker network, three drone containers and the ROS container, about 2 min):
#   docker/run_demo.sh                      # nominal flight
#   SCENARIO=figure3 docker/run_demo.sh     # start points of Fig. 3b of the paper instead of those of the GUI
#   SCENARIO=dropout docker/run_demo.sh     # poses of drone 1 stop for 3 s in flight
#   SCENARIO=no_pose docker/run_demo.sh     # negative control: must print FAIL
# Options: SEED=1  OUT=<existing dir for CSV, logs and a GUI screenshot>  SUBNET_PREFIX=172.31.90
#          ROS_LIMITS / DRONE_LIMITS (docker resource limits; the ROS container needs about 2.3 CPUs).
# No GPU, no display and no Internet access are needed at run time.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ffmpeg git python3-opencv python3-pip python3-tk xvfb \
        ros-noetic-cv-bridge ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-std-srvs \
        ros-noetic-tf ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Last versions with Python 3.8 wheels. DJITelloPy's opencv-python requirement is met by python3-opencv.
RUN pip3 install --no-cache-dir numpy==1.24.4 av==12.3.0 pillow==10.4.0

# README "Modified DJITelloPy Installation". The gitlink src/DJITelloPy (5ca3b98) has no .gitmodules and is older
# than the get_frame_read(port=...) that the nodes call, so the head of the fork is pinned instead.
RUN git clone https://github.com/vvEverett/DJITelloPy.git /catkin_ws/src/tello_ros/src/DJITelloPy \
    && git -C /catkin_ws/src/tello_ros/src/DJITelloPy checkout -q 33fb54fd968a1afceb11db6bd41f9db94bb2a222 \
    && pip3 install --no-cache-dir --no-deps -e /catkin_ws/src/tello_ros/src/DJITelloPy

COPY . /catkin_ws/src/tello_ros
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws && catkin_make -j2

# Camera clips of the fake drones: 10 s, 960x720, 30 fps, 2.9 Mbit/s (paper, Table II), one colour per drone.
# Encoded here, so that the fake drones need almost no CPU in flight.
RUN mkdir /opt/fake_video && for colour in red lime blue; do \
        ffmpeg -loglevel error -f lavfi -i "color=c=${colour}:s=960x720:r=30:d=10,noise=alls=12:allf=t" \
            -pix_fmt yuv420p -c:v libx264 -preset ultrafast -tune zerolatency -g 30 -b:v 2876k \
            "/opt/fake_video/${colour}.mp4" || exit 1; done

ARG UID=1000
RUN useradd --create-home --uid "${UID}" osrr
USER osrr
WORKDIR /home/osrr
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash", "/catkin_ws/src/tello_ros/docker/demo/ros_side.sh"]
