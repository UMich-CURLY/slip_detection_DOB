# Slip Detection (DOB), IROS 2023: ROS 1 Noetic build and headless replay of the paper's two sequences.
#
#   docker build -t slip_detection_dob .
#   docker run --rm slip_detection_dob                      # both sequences through ROS, about 3 minutes
#   docker run --rm slip_detection_dob docker/variants.sh   # deterministic replays: settings, baseline
#   docker run --rm -v "$PWD/out:/out" -e OUT_DIR=/out slip_detection_dob     # keep the logs
#
# The README's rosbag folders are empty, but the git history holds the filter inputs of both sequences
# (commit 139f1c1, data/2022-slip_detection): docker/fetch_inputs.sh downloads those files (39 MB with the authors' logs).
# CPU only. Extra node settings can be given with SETTINGS="enable_body_vel_est:=false ...".
FROM ros:noetic-ros-base-focal

# The image's apt source may be snapshots.ros.org (403 Forbidden): use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-pil ros-noetic-tf ros-noetic-nav-msgs ros-noetic-message-filters libeigen3-dev libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m demo && mkdir -p /ws/src/husky_inekf /data && chown -R demo /ws /data
USER demo

COPY --chown=demo docker/fetch_inputs.sh /ws/fetch_inputs.sh
RUN bash /ws/fetch_inputs.sh /data

COPY --chown=demo CMakeLists.txt package.xml /ws/src/husky_inekf/
COPY --chown=demo include /ws/src/husky_inekf/include
COPY --chown=demo src /ws/src/husky_inekf/src
COPY --chown=demo config /ws/src/husky_inekf/config
COPY --chown=demo launch /ws/src/husky_inekf/launch
COPY --chown=demo matlab/disturbance.txt /data/authors/head_disturbance.txt
# Only read by the informative check of Tables II and IV (docker/figure_check.py)
COPY --chown=demo figures/vel_ori_44_57.png figures/disturbance.png /data/figures/
COPY --chown=demo docker/replay /ws/src/slip_replay
RUN . /opt/ros/noetic/setup.sh && cd /ws && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release

COPY --chown=demo docker /ws/docker
WORKDIR /ws
ENTRYPOINT ["/ws/docker/entrypoint.sh"]
CMD ["docker/run_demo.sh"]
