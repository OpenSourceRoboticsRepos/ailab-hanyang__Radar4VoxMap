# Radar4VoxMap (ICRA 2025) -- headless replication image (ROS 1 Noetic, CPU only)
#
# Build:
#   docker build --progress=plain -t osrr/ailab-hanyang__radar4voxmap:demo .
# Demo (synthetic 4D-radar sequence with Doppler + RCS, ATE/RPE vs ground truth):
#   docker run --rm --name osrr_radar4voxmap -e ROS_MASTER_URI=http://localhost:11407 \
#       osrr/ailab-hanyang__radar4voxmap:demo
#   2-D variant (unreliable on this simulation: drifts/stalls in most runs, see log):
#     docker run --rm -e SYN_RAMP=0 osrr/ailab-hanyang__radar4voxmap:demo /docker/run_demo.sh 2d
#   Simulation knobs: SYN_RAMP (s to accelerate from rest, 0 = start moving, default 4),
#     SYN_MOVERS (0/1), SYN_CLUTTER (ghost points per scan, default 15)
# Own data (e.g. VoD bag, after requesting access):
#   docker run --rm -it -v /path/bags:/bags osrr/ailab-hanyang__radar4voxmap:demo bash
#   roslaunch radar_4_vox_map radar_4_vox_map_ros.launch &  rosbag play /bags/xxx.bag
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo cmake build-essential git \
        libeigen3-dev libpcl-dev libsuitesparse-dev libtbb-dev qtbase5-dev \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-tf2-eigen \
        ros-noetic-topic-tools ros-noetic-jsk-recognition-msgs ros-noetic-rosbag \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws/src/radar_4_vox_map
COPY . .
# The package's CMakeLists runs thrid_party_library/g2o/build_g2o.sh (sudo make install
# into /usr/local). Run it here once so catkin_make finds the build/ dir and skips it.
RUN cd thrid_party_library/g2o && sed -i 's/make -j8/make -j$(nproc)/' build_g2o.sh && bash build_g2o.sh && ldconfig
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j$(nproc)

COPY docker/ /docker/
RUN chmod +x /docker/*.sh /docker/*.py
ENV ROS_MASTER_URI=http://localhost:11407
CMD ["/docker/run_demo.sh", "3d"]
