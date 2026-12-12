# multi_sensor_calibration (TU Delft IV, ICRA 2019): extrinsic lidar / camera / radar calibration tool.
# ROS 1 Melodic (Ubuntu 18.04), the distribution the README says the code was tested on.
#
# Build:
#   docker build --progress=plain -t osrr/tudelft-iv__multi_sensor_calibration:demo .
#
# Headless demo (default command, CPU only, ~1 min):
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=9 \
#       osrr/tudelft-iv__multi_sensor_calibration:demo
#   1. lidar_detector_cli on the bundled lidar.pcd (4 circle centres of the calibration board)
#   2. mono_detector_cli on the two bundled camera images (circle detection + PnP)
#   3. optimizer (optimization/src/main.py) on the bundled CSV board detections:
#      FCPE, MCPE, PSE, outlier example with/without ignore file, 4-sensor MCPE example;
#      RMSEs are compared with the values printed in the README
#   4. full ROS pipeline: roscore + accumulator + optimizer server, load example_data.yaml,
#      call /accumulator/optimize and compare the RMSEs with the README
#   Ends with "[demo] RESULT: PASS|FAIL". Figures/results go to /out (mount -v $PWD/out:/out to keep them).
#
# Other entry points:
#   docker run --rm -it osrr/tudelft-iv__multi_sensor_calibration:demo bash
#   cd /catkin_ws/src/multi_sensor_calibration/optimization && \
#     python3 src/main.py --lidar data/example_data/lidar.csv --camera data/example_data/camera.csv \
#       --radar data/example_data/radar.csv --calibration-mode 3 --visualise

FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive \
    MPLBACKEND=Agg \
    LANG=C.UTF-8 LC_ALL=C.UTF-8

# The ROS apt key shipped in old images expired in 2025; refresh it before apt-get update.
RUN rm -f /etc/apt/sources.list.d/ros*.list /usr/share/keyrings/ros*.gpg \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
         -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
         > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential libeigen3-dev libyaml-cpp-dev \
        ros-melodic-pcl-ros ros-melodic-cv-bridge ros-melodic-image-geometry \
        ros-melodic-camera-calibration-parsers ros-melodic-ros-numpy \
        ros-melodic-astuff-sensor-msgs ros-melodic-kdl-parser ros-melodic-urdf \
        ros-melodic-stereo-msgs ros-melodic-visualization-msgs \
        python3-dev python3-setuptools python3-pip python3-numpy python3-scipy \
        python3-matplotlib python3-yaml python3-sklearn \
    && rm -rf /var/lib/apt/lists/*

# Python 3.6 era pins (rospkg/catkin_pkg let rospy run under python3 on Melodic).
# (PIP_NO_CACHE_DIR in the env crashes bionic's pip 9, so pass --no-cache-dir instead.)
RUN python3 -m pip install --no-cache-dir --upgrade "pip<22" \
    && python3 -m pip install --no-cache-dir "rmsd==1.4" "rospkg==1.4.0" "catkin_pkg==0.4.24" "tikzplotlib==0.9.8"

COPY . /catkin_ws/src/multi_sensor_calibration
RUN rm -rf /catkin_ws/src/multi_sensor_calibration/.git \
    && . /opt/ros/melodic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j4

WORKDIR /catkin_ws/src/multi_sensor_calibration
CMD ["bash", "/catkin_ws/src/multi_sensor_calibration/docker/run_demo.sh"]
