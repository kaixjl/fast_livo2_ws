# FROM registry.cn-shanghai.aliyuncs.com/slamibot/fast_livo2:1.2
FROM osrf/ros:noetic-desktop-full

RUN apt update && apt install -y git vim python3-catkin-tools openssh-server && apt clean && rm -r /var/lib/apt/lists/*

# install Sophus
RUN cd ~ && git clone https://github.com/strasdat/Sophus.git && cd Sophus && git checkout a621ff && \
    sed -i -e 's/unit_complex_.real() = 1./unit_complex_.real(1.)/g' sophus/so2.cpp && \
    sed -i -e 's/unit_complex_.imag() = 0./unit_complex_.imag(0.)/g' sophus/so2.cpp && \
    mkdir build && cd build && cmake .. && make && make install && cd ~ && rm -r Sophus/.git

# install Livox-SDK
RUN cd ~ && git clone https://github.com/Livox-SDK/Livox-SDK.git && cd Livox-SDK && \
    mkdir -p build && cd build && cmake .. && make && make install && cd ~ && rm -r Livox-SDK/.git

# install dependencies for ERASOR
RUN apt update && apt install -y ros-noetic-jsk-recognition ros-noetic-jsk-common-msgs ros-noetic-jsk-rviz-plugins && apt clean && rm -r /var/lib/apt/lists/*

# other configurations
RUN sed -i 's/^.*PermitRootLogin.*$/PermitRootLogin yes/' /etc/ssh/sshd_config
RUN sed -i 's/^.*PasswordAuthentication.*$/PasswordAuthentication yes/' /etc/ssh/sshd_config
RUN sed -i 's/^.*X11UseLocalhost.*$/X11UseLocalhost no/' /etc/ssh/sshd_config
RUN echo root:123 | chpasswd
RUN echo "service ssh start" > /start.sh

ENV NVIDIA_DRIVER_CAPABILITIES=all

EXPOSE 22

# Source the ROS setup file
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc

################################
## ADD ANY CUSTOM SETUP BELOW ##
################################
