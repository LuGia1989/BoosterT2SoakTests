# Dockerfile for the 'ros2-thermal' container (built and started by compose.yaml).
#
# One image for the whole T2 thermal stress test. It merges the old thor-ros2
# image (ROS 2 Jazzy + stress-ng, kept as Dockerfile.bak) into the NVIDIA
# PyTorch image that docker-run-pytorch-cuda.sh ran:
#
#   compute_stress.sh  ->  stress-ng
#   gpu_burn.py        ->  PyTorch with CUDA 13, from the NVIDIA image
#   sensor_load.py     ->  ROS 2 Jazzy (rclpy and the sensor message packages)
#
# The PyTorch 25.08 image is Ubuntu 24.04 with Python 3.12 and NumPy 1.26.4,
# which is exactly what the ROS 2 Jazzy packages are built for, so ROS 2 goes
# on top from the regular ROS apt repository.
FROM nvcr.io/nvidia/pytorch:25.08-py3

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    ROS_DISTRO=jazzy \
    ROS_DOMAIN_ID=42 \
    PYTHONUNBUFFERED=1

# ROS 2 apt repository and signing key, set up the way the official ros:jazzy
# images do it: the ros2-apt-source package, pinned by checksum.
ARG ROS_APT_SOURCE_VERSION=1.3.0
ARG ROS_APT_SOURCE_SHA256=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
RUN curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" && \
    echo "${ROS_APT_SOURCE_SHA256}  /tmp/ros2-apt-source.deb" | sha256sum --strict --check && \
    apt-get update && \
    apt-get install -y --no-install-recommends /tmp/ros2-apt-source.deb && \
    rm -f /tmp/ros2-apt-source.deb && \
    rm -rf /var/lib/apt/lists/*

# ROS 2 base (rclpy, sensor/nav/tf2 messages, ros2 CLI), the packages from the old
# thor-ros2 image, image_tools (cam2image, a test camera publisher), and the ROS
# build tools. python3-pip is left out on purpose: pip, NumPy and the CUDA build
# of PyTorch all come from the NVIDIA image.
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-jazzy-ros-base \
        ros-jazzy-demo-nodes-cpp \
        ros-jazzy-demo-nodes-py \
        ros-jazzy-example-interfaces \
        ros-jazzy-image-tools \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-vcstool \
        stress-ng \
        htop \
        sysstat \
        procps \
        util-linux \
        iproute2 \
        iputils-ping \
        curl \
        git \
        nano \
        vim && \
    rm -rf /var/lib/apt/lists/*

RUN rosdep init && \
    rosdep update --rosdistro "$ROS_DISTRO"

# NVIDIA's PyTorch build is compiled against NumPy 1.x: under NumPy 2 it warns
# "A module that was compiled using NumPy 1.x cannot be run in NumPy 2" and
# torch.from_numpy() fails, which breaks any ROS message -> NumPy -> tensor code.
# Pin the installed NumPy so a later `pip install` cannot upgrade it. (The NVIDIA
# image already points pip at this constraints file through PIP_CONSTRAINT.)
RUN python3 -c 'import numpy; print("numpy==" + numpy.__version__)' >> /etc/pip/constraint.txt

# Source ROS 2 in every bash shell. Interactive shells read /etc/bash.bashrc, and
# the NVIDIA image sets BASH_ENV=/etc/bash.bashrc, so non-interactive bash reads
# it too: scripts, `docker exec ros2-thermal bash -c "..."`, and the image's
# entrypoint, which passes ROS on to `docker compose run` commands. The line goes
# first, above the file's "not interactive: stop here" check.
RUN sed -i '1i source /opt/ros/jazzy/setup.bash' /etc/bash.bashrc

WORKDIR /workspace

CMD ["bash"]
