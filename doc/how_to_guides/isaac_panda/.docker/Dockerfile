ARG ROS_DISTRO=jazzy

FROM moveit/moveit2:${ROS_DISTRO}-source AS base-lyrical
ARG CUDA_MAJOR_VERSION=13
ARG CUDA_MINOR_VERSION=3
ENV CUDA_MAJOR_VERSION=${CUDA_MAJOR_VERSION}
ENV CUDA_MINOR_VERSION=${CUDA_MINOR_VERSION}

FROM moveit/moveit2:${ROS_DISTRO}-source AS base-jazzy
ARG CUDA_MAJOR_VERSION=12
ARG CUDA_MINOR_VERSION=6
ENV CUDA_MAJOR_VERSION=${CUDA_MAJOR_VERSION}
ENV CUDA_MINOR_VERSION=${CUDA_MINOR_VERSION}

FROM moveit/moveit2:${ROS_DISTRO}-source AS base-humble
ARG CUDA_MAJOR_VERSION=11
ARG CUDA_MINOR_VERSION=8
ENV CUDA_MAJOR_VERSION=${CUDA_MAJOR_VERSION}
ENV CUDA_MINOR_VERSION=${CUDA_MINOR_VERSION}

FROM base-${ROS_DISTRO}

SHELL ["/bin/bash", "-c", "-o", "pipefail"]

ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}
ARG TORCH_CUDA_INDEX

# Bring the container up to date to get the latest ROS sync
# hadolint ignore=DL3008, DL3013
RUN apt-get update && apt-get upgrade -y && rosdep update

# Install packages required to run the demo
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    wget \
    python3-pip \
    ca-certificates && \
    rm -rf /var/lib/apt/lists/*

# Copy moveit2_tutorials source code from repository root
COPY . src/moveit2_tutorials

# Build topic_based_ros2_control and moveit2_tutorials from source
RUN git clone https://github.com/PickNikRobotics/topic_based_ros2_control.git -b main src/topic_based_ros2_control && \
    apt-get update && \
    rosdep update && \
    rosdep install -r --from-paths src/topic_based_ros2_control src/moveit2_tutorials --ignore-src --rosdistro ${ROS_DISTRO} -y && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /root/ws_moveit/install/setup.sh && \
    colcon build --packages-select topic_based_ros2_control moveit2_tutorials --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf /var/lib/apt/lists/*

# Install CUDA
ENV DEBIAN_FRONTEND=noninteractive
RUN UBUNTU_VERSION=$(source /etc/os-release && echo "ubuntu${VERSION_ID//./}") && \
    CUDA_MAJOR="${CUDA_MAJOR_VERSION}" && \
    CUDA_MINOR="${CUDA_MINOR_VERSION}" && \
    if [ "${CUDA_MAJOR}" = "13" ] && [ "${CUDA_MINOR}" = "3" ]; then \
      case "${UBUNTU_VERSION}" in \
        ubuntu2404) CUDA_MAJOR="12"; CUDA_MINOR="6" ;; \
        ubuntu2204) CUDA_MAJOR="11"; CUDA_MINOR="8" ;; \
      esac; \
    fi && \
    wget https://developer.download.nvidia.com/compute/cuda/repos/${UBUNTU_VERSION}/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && \
    rm cuda-keyring_1.1-1_all.deb && \
    apt-get update && \
    apt-get -y install --no-install-recommends \
      cuda-cudart-${CUDA_MAJOR}-${CUDA_MINOR} \
      cuda-compat-${CUDA_MAJOR}-${CUDA_MINOR} \
      cuda-toolkit-${CUDA_MAJOR}-${CUDA_MINOR} && \
    rm -rf /var/lib/apt/lists/*
ENV PATH=/usr/local/nvidia/bin:/usr/local/cuda/bin:$PATH
ENV LD_LIBRARY_PATH=/usr/local/nvidia/lib:/usr/local/nvidia/lib64${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}

# Install pytorch
RUN UBUNTU_VERSION=$(source /etc/os-release && echo "ubuntu${VERSION_ID//./}") && \
    CUDA_MAJOR="${CUDA_MAJOR_VERSION}" && \
    CUDA_MINOR="${CUDA_MINOR_VERSION}" && \
    if [ "${CUDA_MAJOR}" = "13" ] && [ "${CUDA_MINOR}" = "3" ]; then \
      case "${UBUNTU_VERSION}" in \
        ubuntu2404) CUDA_MAJOR="12"; CUDA_MINOR="6" ;; \
        ubuntu2204) CUDA_MAJOR="11"; CUDA_MINOR="8" ;; \
      esac; \
    fi && \
    TORCH_INDEX="${TORCH_CUDA_INDEX}" && \
    if [ -z "${TORCH_INDEX}" ]; then \
      if [ "${CUDA_MAJOR}" -le 12 ]; then \
        TORCH_INDEX="cu${CUDA_MAJOR}${CUDA_MINOR}"; \
      else \
        TORCH_INDEX="cu${CUDA_MAJOR}0"; \
      fi; \
    fi && \
    PIP_BREAK_FLAG="" && \
    if pip3 install --help 2>&1 | grep -q -- '--break-system-packages'; then \
      PIP_BREAK_FLAG="--break-system-packages"; \
    fi && \
    pip3 install --no-cache-dir ${PIP_BREAK_FLAG} \
      torch torchvision \
      --index-url "https://download.pytorch.org/whl/${TORCH_INDEX}"

# Use Fast DDS as middleware and load the required config for NVIDIA Isaac Sim.
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
RUN mkdir -p /opt/.ros
COPY ./doc/how_to_guides/isaac_panda/.docker/fastdds.xml /opt/.ros/fastdds.xml
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/.ros/fastdds.xml

ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility
ENV NVIDIA_REQUIRE_CUDA="cuda>=${CUDA_MAJOR_VERSION}.${CUDA_MINOR_VERSION}"

# Set up the entrypoint for both container start and interactive terminals.
COPY ./doc/how_to_guides/isaac_panda/.docker/ros_entrypoint.sh /opt/.ros/
RUN chmod +x /opt/.ros/ros_entrypoint.sh && \
    echo "source /opt/.ros/ros_entrypoint.sh" >> ~/.bashrc
ENTRYPOINT [ "/opt/.ros/ros_entrypoint.sh" ]
