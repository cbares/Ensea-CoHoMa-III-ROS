FROM ros:jazzy

ARG USERNAME=theseus
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Rename default user
ARG OLD_USERNAME=ubuntu
RUN usermod --login $USERNAME --move-home --home /home/$USERNAME $OLD_USERNAME\
    && groupmod --new-name $USERNAME $OLD_USERNAME \
    && apt-get update \
    && apt-get install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

RUN apt-get update && apt-get upgrade -y
RUN apt-get update && apt-get install -y python3-pip
ENV SHELL=/bin/bash

# ********************************************************
# * Anything else you want to do like clean up goes here *
# ********************************************************

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-joy-teleop ros-${ROS_DISTRO}-joy \
    ros-${ROS_DISTRO}-teleop-twist-joy ros-${ROS_DISTRO}-teleop-twist-keyboard \ 
    ros-${ROS_DISTRO}-joy-linux ros-${ROS_DISTRO}-joy-tester

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-urdf-tutorial ros-${ROS_DISTRO}-control-toolbox
RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-rqt*

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-ros2-control ros-${ROS_DISTRO}-ros2-controllers
RUN apt-get update && apt-get install -y libcxx-serial-dev libcxx-serial1
# IMU (mpu9250_ROS2_driver, orientation filter)
RUN apt-get update && apt-get install -y libi2c-dev ros-${ROS_DISTRO}-imu-filter-madgwick
# IMU display in RViz (urdf/view_robot.rviz)
RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-rviz-imu-plugin

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup ros-${ROS_DISTRO}-nav2-rviz-plugins ros-${ROS_DISTRO}-twist-mux

# rosdep request to install dependencies:
RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-ros2-controllers-test-nodes liburdfdom-tools

# dependencies for LSlidar
RUN apt-get update && apt-get install -y libpcl-dev ros-${ROS_DISTRO}-pcl-ros ros-${ROS_DISTRO}-diagnostic-updater 
RUN apt-get update && apt-get install -y libflann-dev libpcap-dev

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-rmw-cyclonedds-cpp ros-${ROS_DISTRO}-rmw-zenoh-cpp
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-slam-toolbox ros-${ROS_DISTRO}-nav2-route
# Navigation (modelidar/launch/navigation.launch.py): odometry EKF, websocket for the web interface
RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-rosbridge-server python3-scipy

RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-sdformat-urdf
# Camera (libcamera, Raspberry Pi support included), MJPEG stream for web pages, JPEG images
# in RViz, calibration (on the PC)
RUN apt-get update && apt-get install -y ros-${ROS_DISTRO}-camera-ros \
    ros-${ROS_DISTRO}-web-video-server ros-${ROS_DISTRO}-compressed-image-transport \
    ros-${ROS_DISTRO}-camera-calibration

# Packages installed by the later RUN lines may bring newer versions of shared ROS
# libraries (e.g. diagnostic_updater) than the ones the earlier lines were built against:
# bring everything to the same snapshot (full-upgrade: with their new dependencies), or a
# node may fail with "undefined symbol".
RUN apt-get update && apt-get full-upgrade -y

# libcamera of the ROS packages, rebuilt (same version) on the Pi: the package strips its IPA
# modules after signing them, so libcamera finds the signatures invalid and runs the Raspberry
# Pi IPA in a separate process, where it crashes ("FATAL Serializer ... A list of V4L2
# controls requires a ControlInfoMap"). Built and signed here, the IPA runs in the camera
# process. Only the Raspberry Pi 4 pipeline (rpi/vc4); held so that apt keeps this build.
# Not needed on the PC (no MIPI camera): LIBCAMERA_REBUILD=auto builds it on arm64 only.
ARG LIBCAMERA_REBUILD=auto
RUN if [ "$LIBCAMERA_REBUILD" = 1 ] || { [ "$LIBCAMERA_REBUILD" = auto ] && [ "$(dpkg --print-architecture)" = arm64 ]; }; then \
      set -e; \
      v=$(dpkg-query -W -f '${Version}' ros-${ROS_DISTRO}-libcamera | cut -d- -f1); \
      apt-get update && apt-get install -y --no-install-recommends git meson ninja-build \
        pkg-config python3-yaml python3-ply python3-jinja2 libyaml-dev libgnutls28-dev \
        openssl libudev-dev; \
      git clone --depth 1 -b v$v https://git.libcamera.org/libcamera/libcamera.git /tmp/libcamera; \
      cd /tmp/libcamera; \
      meson setup build --prefix=/opt/ros/${ROS_DISTRO} --libdir=lib --buildtype=release \
        -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dv4l2=false -Dgstreamer=disabled -Dtest=false \
        -Dlc-compliance=disabled -Dcam=disabled -Dqcam=disabled -Ddocumentation=disabled \
        -Dpycamera=disabled -Dtracing=disabled; \
      ninja -C build install; \
      cd / && rm -rf /tmp/libcamera; \
      apt-mark hold ros-${ROS_DISTRO}-libcamera; \
    fi

# Gazebo simulation (launch/gazebo.launch.py): ros2_control in Gazebo and the topic bridge.
# On the PC only (GAZEBO=auto: amd64), after the libcamera build to keep its cache.
ARG GAZEBO=auto
RUN if [ "$GAZEBO" = 1 ] || { [ "$GAZEBO" = auto ] && [ "$(dpkg --print-architecture)" = amd64 ]; }; then \
      apt-get update && apt-get install -y ros-${ROS_DISTRO}-ros-gz-sim \
        ros-${ROS_DISTRO}-ros-gz-bridge ros-${ROS_DISTRO}-gz-ros2-control; \
    fi

ENV RCUTILS_COLORIZED_OUTPUT=1
USER ${USERNAME}
RUN mkdir -p /home/${USERNAME}/ws/src

WORKDIR /home/${USERNAME}/ws

# Add user to video group to allow access to webcams and dialout for serial devices
RUN sudo usermod --append --groups video,dialout $USERNAME

RUN rosdep update && rosdep install --from-paths /home/${USERNAME}/ws/src --ignore-src -y && sudo chown -R $(whoami) /home/${USERNAME}/ws/
# SHELL ["/bin/bash", "--login", "-c"] 
RUN grep -qF 'TAG1' $HOME/.bashrc || echo 'source /opt/ros/${ROS_DISTRO}/setup.bash # TAG1' >> $HOME/.bashrc
RUN grep -qF 'TAG2' $HOME/.bashrc || echo 'source ~/ws/install/setup.bash # TAG2' >> $HOME/.bashrc

# colcon silently skips a package it cannot find (e.g. submodule not checked out): check
# that each one was built, so that the image build fails instead of the containers.
RUN --mount=type=bind,from=src,target=src/modelidar \
    --mount=type=bind,from=mpu9250,target=src/mpu9250_ROS2_driver \
    /bin/bash -c "source  /opt/ros/${ROS_DISTRO}/setup.bash; colcon build --symlink-install --packages-select modelidar mpu9250driver" \
    && for p in modelidar mpu9250driver; do \
         test -d install/$p || { echo "ERROR: package $p not built (git submodule update --init?)"; exit 1; }; \
       done

COPY --chmod=+x <<-"EOF" /entrypoint.sh
#!/bin/bash -l
source /opt/ros/${ROS_DISTRO}/setup.bash
source ~/ws/install/setup.bash
export DISPLAY=:0
exec "$@"
EOF
# COPY -chmod work only with in octal value in some Dockerfile
RUN sudo chmod +x /entrypoint.sh 

ENTRYPOINT ["/entrypoint.sh"]
# CMD [ "ros2", "launch", "modelidar", "view_robot.launch.py"]
CMD [ "ros2", "launch", "modelidar", "modelidar.launch.py"]
# CMD ["tail", "-f", "/dev/null"]
