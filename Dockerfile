# CM-LIUW-Odometry (IROS 2025): LiDAR-inertial-UWB-wheel IESKF odometry, ROS 1 Noetic.
#
# Build (the livox_ros_driver submodule is fetched inside the image, so a plain
# clone without --recursive is enough):
#   docker build -t cm-liuw-odometry .
#
# Headless demo (CPU only, about 8 minutes): synthesizes a 120 m feature-poor
# tunnel bag (32-ring LiDAR, IMU, wheel odometry, 4 UWB anchors covering the first
# ~36 m), runs cm_liuw_slam four times (LIO, LIU, LIW, LIUW) and compares each
# trajectory with the simulated ground truth:
#   docker run --rm cm-liuw-odometry
#   -> prints a per-mode table and "[demo] RESULT: PASS|FAIL"
#
# Keep the generated bag, trajectories and metrics on the host:
#   docker run --rm -v "$PWD/out:/out" -e DEMO_OUT=/out cm-liuw-odometry
#
# Only some modes:  -e DEMO_MODES="LIO:false:false LIUW:true:true"  (label:use_wheel:use_uwb)
#
# Run on your own bag (e.g. the authors' coal-mine bag from Baidu Netdisk) headless,
# with the paper's coal-mine config:
#   docker run --rm -it -v /path/to/bags:/bags cm-liuw-odometry bash
#   source /ws/devel/setup.bash
#   roslaunch /ws/docker/demo.launch \
#       config:=/ws/src/cm_liuw_odometry/config/geode_alpha_mid360.yaml &
#   rosbag play /bags/<sequence>.bag

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

# The image's apt source (snapshots.ros.org/noetic/final) now answers 403 for the
# package index; packages.ros.org still serves Noetic for focal.
ADD https://raw.githubusercontent.com/ros/rosdistro/master/ros.key /tmp/ros.key
RUN gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key \
    && rm /tmp/ros.key \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
        > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -f /etc/apt/sources.list.d/ros1-snapshots.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3-catkin-tools python3-dev python3-numpy \
        libboost-all-dev libceres-dev libeigen3-dev libgeographic-dev \
        libgflags-dev libgoogle-glog-dev libopencv-dev libpcl-dev \
        ros-noetic-eigen-conversions ros-noetic-pcl-ros ros-noetic-tf-conversions \
        ros-noetic-rosbag ros-noetic-nav-msgs ros-noetic-visualization-msgs \
        ros-noetic-sophus \
    && rm -rf /var/lib/apt/lists/*

# Livox-SDK (needed by livox_ros_driver, which provides the CustomMsg type)
RUN git clone --depth 1 --branch v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /opt/Livox-SDK \
    && cmake -S /opt/Livox-SDK -B /opt/Livox-SDK/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/Livox-SDK/build -j3 \
    && cmake --install /opt/Livox-SDK/build \
    && rm -rf /opt/Livox-SDK

COPY . /ws
WORKDIR /ws

# Submodule pinned by upstream (src/livox_ros_driver -> 3d240d5)
RUN if [ ! -f src/livox_ros_driver/package.xml ]; then \
        rm -rf src/livox_ros_driver \
        && git clone https://github.com/Livox-SDK/livox_ros_driver.git src/livox_ros_driver \
        && git -C src/livox_ros_driver checkout 3d240d5666129e1a3052e78ee8487a04b08fdda3; \
    fi

RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_PGO=OFF \
    && catkin build -j3 -p1 common_msgs livox_ros_driver cm_liuw_odometry

RUN useradd -m -u 1000 liuw \
    && chown -R liuw:liuw /ws \
    && chmod +x /ws/docker/run_demo.sh

USER liuw
ENV ROS_HOME=/home/liuw/.ros
CMD ["/ws/docker/run_demo.sh"]
