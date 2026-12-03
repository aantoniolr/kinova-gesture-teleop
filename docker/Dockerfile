# Imagen ROS1 Noetic para el Kinova MICO² (motion_director + kinova-ros)
# Construir:  docker build -t ros1-kinova docker/
FROM osrf/ros:noetic-desktop-full

RUN apt-get update && apt-get install -y \
    python3-pip python3-catkin-tools git \
    ros-noetic-moveit ros-noetic-trac-ik-kinematics-plugin \
    ros-noetic-ros-control ros-noetic-ros-controllers \
    ros-noetic-effort-controllers ros-noetic-joint-trajectory-controller \
    libusb-1.0-0-dev \
    ros-noetic-rosbridge-server ros-noetic-teleop-twist-keyboard ros-noetic-kdl-parser-py \
    python3-pykdl python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*



# El workspace NO va dentro de la imagen: se monta desde el host
WORKDIR /root/catkin_ws
RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc \
 && echo "[ -f /root/catkin_ws/devel/setup.bash ] && source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc
