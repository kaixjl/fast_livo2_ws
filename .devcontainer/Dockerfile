FROM registry.cn-shanghai.aliyuncs.com/slamibot/fast_livo2:1.1

RUN apt update && apt install -y python3-catkin-tools openssh-server && apt clean && rm -r /var/lib/apt/lists/*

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
