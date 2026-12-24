# QLIO: Quantized LiDAR-Inertial Odometry (IROS 2025), built on FAST-LIO2, ROS 1 Noetic, CPU only, headless.
#
# Build:   docker build -t qlio:demo .
#
# Data:    the paper evaluates on MCD-NTU (https://mcdviral.github.io/Download.html, Google Drive, CC BY-NC-SA).
#          For ntu_day_02 (D02, 3 min 49 s) <data> needs
#            ntu_day_02_mid70.bag (196 MB), ntu_day_02_vn100.bag (12 MB) and the ground truth pose_inW.csv.
#          docker/fetch_mcd_d02.sh <data> downloads them (Google Drive may answer "quota exceeded": retry later).
#
# Demo:    docker run --rm -v <data>:/data:ro qlio:demo          (about 17 minutes, 2 CPU cores)
#          Four runs of 4 minutes (bags at 1.0x, simulated clock), each with the ATE (SE(3) alignment):
#          the released Mid70 launch parameters (they diverge on D02), the same with float_or_fixed:=false,
#          and the same without quantization with rQrs on and off (Table I). The exit code covers the last two.
#          env: RUNS (list of published|fixed|unquant:on|off, see docker/run_demo.sh), STRICT=1 (exit code covers
#               all runs), RATE (default 1.0), ATE_MAX (m, default 0.48 = 2 x the paper's 0.24 m),
#               QLIO_OUT (results folder, default a fresh temporary one), QLIO_ARGS (extra name:=value launch
#               arguments), QLIO_BAGS, QLIO_GT, QLIO_CONFIG
#
# The upstream launch files start rviz and write to /home/<author>/... paths; docker/qlio_headless.launch
# has the same QLIO parameters without the GUI and the timing log. livox_ros_driver is replaced by docker/livox_ros_driver,
# a message-only package with the driver's CustomMsg/CustomPoint definitions (built in place by catkin).

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-dev python3-numpy python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# The message headers are built first: the CMakeLists has no dependency of the node on Pose6D.h.
RUN useradd -m -u 1000 qlio
COPY --chown=qlio:qlio . /catkin_ws/src/QLIO
RUN chmod +x /catkin_ws/src/QLIO/docker/*.sh /catkin_ws/src/QLIO/docker/*.py \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 livox_ros_driver_generate_messages_cpp fast_lio_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 \
    && chown -R qlio:qlio /catkin_ws

ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 MPLBACKEND=Agg
USER qlio
CMD ["/catkin_ws/src/QLIO/docker/run_demo.sh"]
