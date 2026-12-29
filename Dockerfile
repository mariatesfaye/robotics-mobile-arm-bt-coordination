# ROS 2 Humble + Gazebo Fortress. Host is Ubuntu 24.04; Humble is 22.04-only.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV GZ_VERSION=fortress

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-gz \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-image \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-simple-commander \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-moveit \
    ros-humble-moveit-configs-utils \
    ros-humble-moveit-ros-planning-interface \
    ros-humble-moveit-ros-move-group \
    ros-humble-ur-description \
    ros-humble-ur-moveit-config \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-xacro \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf-transformations \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros \
    ros-humble-behaviortree-cpp-v3 \
    ros-humble-behaviortree-cpp \
    ros-humble-controller-manager \
    ros-humble-gz-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-std-srvs \
    ros-humble-topic-tools \
    ros-humble-joint-trajectory-controller \
    ros-humble-position-controllers \
    python3-pip \
    python3-colcon-common-extensions \
    python3-vcstool \
    python3-opencv \
    python3-numpy \
    python3-scipy \
    python3-transforms3d \
    python3-pytest \
    python3-lxml \
    && rm -rf /var/lib/apt/lists/*

# The base image ships tf2 0.25.22, which can deadlock while a laser scan and a transform
# arrive together: Nav2 then freezes for good (ros2/geometry2 #982, fixed in 0.25.24).
RUN apt-get update && apt-get install -y --only-upgrade 'ros-humble-tf2*' ros-humble-geometry2 \
    && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-humble-tf2)" ge 0.25.24 \
    && rm -rf /var/lib/apt/lists/*

ENV GZ_SIM_RESOURCE_PATH=/ws/install/sim_cell/share/sim_cell/models:/ws/src/sim_cell/models
ENV IGN_GAZEBO_RESOURCE_PATH=/ws/install/sim_cell/share/sim_cell/models:/ws/src/sim_cell/models

WORKDIR /ws
COPY docker/entrypoint.sh /usr/local/bin/robotics-entrypoint.sh
RUN chmod +x /usr/local/bin/robotics-entrypoint.sh
COPY . /ws

RUN . /opt/ros/humble/setup.sh && \
    rosdep update --rosdistro humble && \
    rosdep install --from-paths src --ignore-src -r -y || true

ENTRYPOINT ["/usr/local/bin/robotics-entrypoint.sh"]
CMD ["bash"]
