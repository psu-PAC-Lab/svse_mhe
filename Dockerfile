FROM ros:jazzy

RUN apt update && apt install -y \
    ros-jazzy-sensor-msgs \
    ros-jazzy-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY . /ros2_ws/src/svse_mhe
RUN cd /ros2_ws && \
    . /opt/ros/jazzy/setup.sh && \
    colcon build --symlink-install && \
    rm -rf /ros2_ws/src/svse_mhe/build /ros2_ws/src/svse_mhe/install
RUN echo "source /ros2_ws/install/local_setup.bash" >> /root/.bashrc