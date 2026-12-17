# syntax=docker/dockerfile:1
# ==============================================================================================================================
# Immagine del progetto: ROS 2 Humble + pipeline reale (SAM 3 su CPU, PyBullet, client GraspGen) + strumenti per KUKA e RealSense.
# Scelte, versioni e procedura completa: docs/installazione.md
#
#   bash scripts/wsl/docker_shell.sh build          # consigliato: passa il tuo UID/GID all'immagine
#   docker build -f docker/Dockerfile -t surgical-robotics --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" .
#
# Il codice NON e' nell'immagine: il progetto si monta in /workspace (scripts/wsl/docker_shell.sh). Il workspace ROS 2 del robot
# (lbr-stack FRI 1.16) si compila dopo, nel container, con scripts/container/ros2_setup.sh: dipende dal kit del laboratorio in third_party/.
# ==============================================================================================================================

# --- 0. Base ------------------------------------------------------------------------------------------------------------------
# Ubuntu 22.04 + ROS 2 Humble desktop-full (RViz, rqt, Qt, cv_bridge, image_transport, rosdep, colcon), la base del container in
# cui la pipeline e' stata provata. Fissata per IMPRONTA: il tag da solo viene ripubblicato con pacchetti nuovi.
# Per aggiornarla: docker buildx imagetools inspect osrf/ros:humble-desktop-full  (poi ricostruire e rifare le prove).
ARG BASE_IMAGE=osrf/ros:humble-desktop-full@sha256:1db1e4e941d4f77fab55bcd479158a75273329335e86ec468bff280859e8178c
FROM ${BASE_IMAGE}

LABEL org.opencontainers.image.title="surgical-robotics" \
      org.opencontainers.image.description="ROS 2 Humble + pipeline reale KUKA iiwa 7 / RealSense D456 / SAM 3 / client GraspGen" \
      org.opencontainers.image.source="https://github.com/riccaHub03/ROS2Project"

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# --- 1. Pacchetti di sistema (apt), raggruppati per funzione --------------------------------------------------------------------
# Compilazione  ros-dev-tools (colcon, vcstool, rosdep), build-essential (GCC/G++ 11, make), git, sudo: per ROS2_workspace e il kit.
# Python        python3-pip; python3-opencv esplicito: e' l'OpenCV con le finestre usato da cv_bridge e dagli script di calibrazione.
# Robot reale   ros2-control, ros2-controllers (driver lbr-stack e i suoi controller), moveit e moveit-servo, joint-state-publisher(-gui):
#               le dipendenze che rosdep chiede compilando lbr_bringup: gia' nell'immagine, rosdep non deve installare nulla.
# Camera        ros-humble-realsense2-camera (porta librealsense2 2.59.2): camera dal vivo su Linux o riproduzione delle registrazioni .db3.
# Diagnosi      iproute2 (ip, ss), iputils-ping, usbutils (lsusb), tmux (driver + mirror in un terminale): rete FRI, USB, porta 30200.
# Interfacce    python3-pyqt5: finestre Qt del kit (mirror, jog cartesiano).
# Video         ffmpeg: video della simulazione (--sim-video).
# Le versioni dei pacchetti ROS seguono il repository di Humble (i rilasci di una distribuzione sono compatibili fra loro).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-dev-tools build-essential git sudo \
        python3-pip python3-opencv \
        ros-humble-ros2-control ros-humble-ros2-controllers \
        ros-humble-moveit ros-humble-moveit-servo \
        ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
        ros-humble-realsense2-camera \
        iproute2 iputils-ping usbutils tmux \
        python3-pyqt5 \
        ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# --- 2. Pacchetti Python (pip), a versione esatta -----------------------------------------------------------------------------------
# Python di sistema di Ubuntu 22.04 (3.10), lo stesso di ROS Humble: niente venv nell'immagine, perche' rclpy e i messaggi ROS sono
# compilati per questo interprete. Blocco completo in docker/requirements-container.txt (= container provato).
# PyTorch dall'indice CPU: senza le librerie CUDA. SAM 3 gira sulla CPU; la GPU serve a GraspGen, che ha la sua immagine.
COPY docker/requirements-container.txt /tmp/requirements/requirements-container.txt
RUN pip3 install --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple \
        -c /tmp/requirements/requirements-container.txt \
        torch==2.14.1+cpu torchvision==0.29.1+cpu
RUN pip3 install -r /tmp/requirements/requirements-container.txt \
    && python3 -c "import cv2, numpy, setuptools, torch, transformers, pybullet, pyrealsense2, zmq; \
assert numpy.__version__ == '1.26.4', numpy.__version__; \
assert int(setuptools.__version__.split('.')[0]) < 80, 'setuptools >= 80 rompe colcon: ' + setuptools.__version__; \
assert cv2.__file__.startswith('/usr/lib/python3/'), 'OpenCV di pip al posto di quello di apt: ' + cv2.__file__; \
print('pip ok: torch', torch.__version__, '| transformers', transformers.__version__, '| cv2', cv2.__version__)"

# --- 3. Utente con lo stesso UID/GID dell'utente dell'host ----------------------------------------------------------------------------
# Il progetto e' montato in /workspace: lavorando come root ogni file creato (build, output, __pycache__) diventava di root sull'host
# e git rifiutava i repository ("dubious ownership"). Con lo stesso UID i file restano tuoi. sudo senza password per apt/rosdep.
# Gruppi video, plugdev, dialout: accesso a camera e dispositivi USB quando sono passati al container.
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
RUN if ! getent group "${USER_GID}" >/dev/null; then groupadd --gid "${USER_GID}" "${USERNAME}"; fi \
    && if ! getent passwd "${USER_UID}" >/dev/null; then \
           useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home --shell /bin/bash "${USERNAME}"; fi \
    && user="$(getent passwd "${USER_UID}" | cut -d: -f1)" \
    && usermod -aG video,plugdev,dialout "${user}" \
    && echo "${user} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${user}" && chmod 0440 "/etc/sudoers.d/${user}"

# --- 4. Ambiente di ogni terminale --------------------------------------------------------------------------------------------------
# L'entrypoint vale solo per il processo principale: i terminali aperti con `docker exec` leggono /etc/bash.bashrc. Qui si caricano ROS 2,
# il workspace del robot se gia' compilato e la libreria `pipeline` del progetto. I terminali del robot caricano in piu'
# scripts/container/robot_env.sh (lbr-stack, kit, dominio ROS 30).
# HF_HOME nel progetto: i pesi scaricati da Hugging Face sopravvivono quando il container viene ricreato.
ENV HF_HOME=/workspace/.cache/huggingface
RUN { echo ''; \
      echo '# --- progetto (docker/Dockerfile) ---'; \
      echo 'source /opt/ros/humble/setup.bash'; \
      echo '[ -f /workspace/ROS2_workspace/install/setup.bash ] && source /workspace/ROS2_workspace/install/setup.bash'; \
      echo 'export PYTHONPATH="/workspace${PYTHONPATH:+:$PYTHONPATH}"'; \
    } >> /etc/bash.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh

# Solo l'UID: con "uid:gid" Docker ignorerebbe i gruppi secondari (video, plugdev, dialout).
USER ${USER_UID}
WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]
