FROM ros:jazzy-perception

# Install build dependencies
RUN apt-get clean && \
    apt-get update && \
    apt-get install -y wget \
                       software-properties-common \
                       libfmt-dev \
                       psmisc \
                       libboost-all-dev \
                       python3-pybind11 \
                       libzip-dev \
                       python3-pip \
                       python3-venv \ 
                       libspdlog-dev \
                       ros-jazzy-rviz2 \
                       git \
                       libdw-dev \
                       robin-map-dev \
                       libceres-dev \
                       ros-jazzy-ament-cmake \
                       ros-jazzy-rmw-cyclonedds-cpp \
                       ccache \
                       ninja-build

RUN pip3 install scikit-learn seaborn tqdm tabulate evo rosbag-merge psutil --break-system-packages

WORKDIR /
RUN git clone https://github.com/utiasASRL/pyboreas.git
WORKDIR /pyboreas
RUN git checkout f6865aa
WORKDIR /
RUN pip3 install -e pyboreas --upgrade --ignore-installed --break-system-packages

RUN rm /bin/sh && ln -s /bin/bash /bin/sh

USER root
WORKDIR /
RUN source /ros_entrypoint.sh
RUN echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /root/.bashrc
RUN echo "source /colcon_ws/install/setup.bash" >> /root/.bashrc
