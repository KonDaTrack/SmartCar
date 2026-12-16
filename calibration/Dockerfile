FROM my_ros:noetic

ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-lc"]

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      libnlopt-dev \
      libceres-dev \
      libgoogle-glog-dev \
      libsuitesparse-dev \
      libatlas-base-dev \
      ros-noetic-tf2-sensor-msgs \
      ros-noetic-roslint \
      ros-noetic-rqt-reconfigure \
      python3-pandas \
      python3-scipy \
      python3-matplotlib \
 && rm -rf /var/lib/apt/lists/*

ENV ROS_DISTRO=noetic
ENV HOME=/root
WORKDIR /ws

CMD ["bash"]
