# DUoPAL image, based on the Robotics Lab course Dockerfile.
# Modified 2026 by Salvatore Attanasio (DUoPAL).
# PAL/TIAGo description packages are vendored in the repo (src/);
# the project workspace (~/duopal_ws) is bind-mounted.

FROM osrf/ros:humble-desktop

#Uncomment the following line if you get the "release file is not valid yet" error during apt-get
#	(solution from: https://stackoverflow.com/questions/63526272/release-file-is-not-valid-yet-docker)
#RUN echo "Acquire::Check-Valid-Until \"false\";\nAcquire::Check-Date \"false\";" | cat > /etc/apt/apt.conf.d/10no--check-valid-until

#Environment variables
ENV DEBIAN_FRONTEND=noninteractive
ENV DISPLAY=:0
ENV HOME=/home/user
ENV ROS_DISTRO=humble
SHELL ["/bin/bash", "-c"]

##Gazebo ignition
RUN apt-get update && apt-get install -y lsb-release gnupg curl \
 && curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y ignition-fortress \
 && rm -rf /var/lib/apt/lists/*

##ROS packages: course list
RUN apt-get update && apt-get upgrade -y && apt-get install -y \
    ros-humble-xacro \
    ros-humble-rviz2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-plotjuggler-ros \
    ros-humble-urdf-tutorial \
    ros-humble-ros-ign-bridge \
    ros-humble-ros-gz \
    ros-humble-controller-manager \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-ign-ros2-control \
    ros-humble-joint-state-publisher \
 && rm -rf /var/lib/apt/lists/*

##ROS packages: DUoPAL (non-vendored descriptions, control, navigation)
RUN apt-get update && apt-get install -y \
    ros-humble-omni-base-description \
    ros-humble-realsense2-description \
    ros-humble-gz-ros2-control \
    ros-humble-mecanum-drive-controller \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-kdl-parser \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-teleop-twist-keyboard \
    ros-humble-rqt-robot-steering \
    python3-colcon-common-extensions \
    python3-numpy \
    ros-humble-urdf-test \
    git \
 && rm -rf /var/lib/apt/lists/*

#Add non root user using UID and GID passed as argument
ARG USER_ID=1000
ARG GROUP_ID=1000
ARG RENDER_GID=110
RUN addgroup --gid $GROUP_ID user \
 && adduser --disabled-password --gecos '' --uid $USER_ID --gid $GROUP_ID user \
 && echo "user:user" | chpasswd \
 && echo "user ALL=(ALL:ALL) ALL" >> /etc/sudoers \
 && if ! getent group $RENDER_GID > /dev/null; then groupadd -g $RENDER_GID host_render; fi \
 && usermod -aG video,$(getent group $RENDER_GID | cut -d: -f1) user

USER user
RUN rosdep update --rosdistro ${ROS_DISTRO}

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV COLCON_DEFAULTS_FILE=${HOME}/duopal_ws/colcon_defaults.yaml

#Export env variables to .bashrc
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ${HOME}/.bashrc \
 && echo "[ -f ${HOME}/duopal_ws/install/setup.bash ] && source ${HOME}/duopal_ws/install/setup.bash" >> ${HOME}/.bashrc \
 && echo "source /usr/share/colcon_cd/function/colcon_cd.sh" >> ${HOME}/.bashrc \
 && echo "export _colcon_cd_root=/opt/ros/${ROS_DISTRO}/" >> ${HOME}/.bashrc \
 && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> ${HOME}/.bashrc \
 && echo "export GAZEBO_AUDIO=0" >> ${HOME}/.bashrc

WORKDIR ${HOME}/duopal_ws
