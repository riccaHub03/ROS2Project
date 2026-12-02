# =============================================================================
# Ambiente ROS 2 Humble + pipeline Python (PyBullet, SAM 3, GraspGen client)
#
# Build (dalla radice del repository):
#   docker build -f docker/Dockerfile -t surgical-robotics .
# oppure: bash scripts/docker_shell.sh build
# =============================================================================
FROM osrf/ros:humble-desktop-full

SHELL ["/bin/bash", "-c"]

# ---------------------------------------------------------
# 1. Dipendenze di sistema (APT)
# ---------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    python3-pip \
    python3-venv \
    python3-colcon-common-extensions \
    ros-humble-launch-ros \
    ros-humble-ament-index-python \
    ros-humble-std-msgs \
    ros-humble-sensor-msgs \
    ros-humble-moveit \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-realsense2-camera \
    python3-pyqt5 \
    iproute2 \
    iputils-ping \
    usbutils \
    tmux \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-moveit-servo \
    && rm -rf /var/lib/apt/lists/*
# Robot reale (third_party/medrob_iiwa_kit, scripts/medrob_setup.sh): iproute2 (ip, ss) e iputils-ping servono agli script di rete del
# kit e a diagnosticare la porta FRI (UDP 30200); usbutils (lsusb) a vedere l'adattatore USB-Ethernet; tmux apre driver, finestra e
# mirror in un solo terminale (il container non ha gnome-terminal). La configurazione della scheda di rete si fa nella WSL/host,
# non qui: il container con --network host usa le interfacce dell'host ma senza NET_ADMIN non puo' assegnarsi un IP.
# joint-state-publisher(-gui) e moveit-servo sono le dipendenze che `rosdep install` ha aggiunto compilando lbr_bringup (FRI 1.16).
# ros-humble-realsense2-camera porta anche ros-humble-librealsense2 (a novembre 2026: 2.59.2, come l'SDK Windows e il
# pyrealsense2 fissato sotto; se apt installa una versione diversa, allineare pyrealsense2): pubblica i topic
# della RealSense dal vivo oppure riproduce una registrazione .db3 (parametro rosbag_filename).

# ---------------------------------------------------------
# 2. Dipendenze Python (pip)
# ---------------------------------------------------------
# PyTorch CPU-only
RUN pip3 install --no-cache-dir \
    torch torchvision \
    --index-url https://download.pytorch.org/whl/cpu

# Dipendenze dai package (sam3_ros, transformers, ecc.)
RUN pip3 install --no-cache-dir \
    numpy==1.26.4 \
    Pillow==12.1.1 \
    transformers==5.2.0 \
    "scipy>=1.11" \
    pyrealsense2==2.59.2.11152

# Dipendenze della pipeline (pybullet, trimesh, matplotlib, PyYAML, opencv, huggingface_hub...)
COPY requirements.txt requirements-graspgen-client.txt /tmp/
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

# ---------------------------------------------------------
# 3. Setup Ambiente ROS e Workspace
# ---------------------------------------------------------
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]
WORKDIR /workspace

