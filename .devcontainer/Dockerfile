FROM ros:lyrical-ros-base
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=$USER_UID

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        git \
        libfmt-dev \
        mesa-utils \
        python3-colcon-common-extensions \
        python3-rosdep \
        ros-lyrical-ros2-control \
        ros-lyrical-ros2-controllers \
        ros-lyrical-moveit-core \
        ros-lyrical-robot-state-publisher \
        ros-lyrical-gz-ros2-control \
        ros-lyrical-ros-gz \
        ros-lyrical-rviz2 \
        ros-lyrical-xacro \
        sudo \
    && rm -rf /var/lib/apt/lists/* \
    && if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

RUN echo 'source /opt/ros/lyrical/setup.bash' >> /etc/bash.bashrc

ENV SHELL=/bin/bash
USER $USERNAME
CMD ["/bin/bash"]