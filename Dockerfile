FROM osrf/ros:noetic-desktop-full

# Avoid interactive prompts during apt installs
ENV DEBIAN_FRONTEND=noninteractive

# Extra packages we'll need across the WHOLE project (install once):
#  - apriltag + apriltag_ros : AR-tag (AprilTag) detection from the camera image
#  - teleop_twist_keyboard   : drive the robot with the keyboard
#  - gazebo plugins          : differential-drive + camera plugins
#  - image_proc / cv_bridge  : rectify + handle camera images
#  - python3 numpy/scipy     : the particle filter math
# (Some of these already ship in desktop-full; listing them is harmless and documents intent.)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-apriltag \
    ros-noetic-apriltag-ros \
    ros-noetic-teleop-twist-keyboard \
    ros-noetic-gazebo-ros \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-plugins \
    ros-noetic-xacro \
    ros-noetic-robot-state-publisher \
    ros-noetic-joint-state-publisher \
    ros-noetic-image-transport \
    ros-noetic-image-proc \
    ros-noetic-cv-bridge \
    python3-numpy \
    python3-scipy \
    python3-catkin-tools \
    nano vim git tmux \
 && rm -rf /var/lib/apt/lists/*

# Source ROS (and our workspace, once it's built) in every shell we open
RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
 && echo '[ -f /catkin_ws/devel/setup.bash ] && source /catkin_ws/devel/setup.bash' >> /root/.bashrc \
 && echo 'export QT_X11_NO_MITSHM=1' >> /root/.bashrc

WORKDIR /catkin_ws
CMD ["bash"]
