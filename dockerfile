FROM ros:noetic-ros-core

RUN apt-get update && \
    apt-get install -y \
    ros-noetic-mavros-msgs \
    ros-noetic-tf2-sensor-msgs \
    python3-catkin-tools \
    && rm -rf /var/lib/apt/lists/*