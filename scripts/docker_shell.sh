#!/usr/bin/env bash
# Costruisce l'immagine del progetto e apre (o crea) il suo container. Scelte e procedura: docs/installazione.md
#
#   bash scripts/docker_shell.sh build     # costruisce l'immagine da docker/Dockerfile con il tuo UID/GID
#   bash scripts/docker_shell.sh           # entra nel container (lo crea o lo avvia se serve)
#   USB_DEVICES=1 bash scripts/docker_shell.sh   # alla CREAZIONE: passa camera e dispositivi USB (solo Linux nativo)
#
# Variabili: IMAGE_NAME (surgical-robotics), CONTAINER_NAME (surgical_ros2), USB_DEVICES (0).
# Le opzioni di `docker run` valgono solo quando il container viene creato: per cambiarle, `docker rm` del container e di nuovo questo
# script (il progetto e' montato da fuori, nel container non si perde nulla di proprio).
set -euo pipefail

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE_NAME="${IMAGE_NAME:-surgical-robotics}"
CONTAINER_NAME="${CONTAINER_NAME:-surgical_ros2}"

if [[ "${1:-}" == "build" ]]; then
    exec docker build -f "$PROJECT_DIR/docker/Dockerfile" -t "$IMAGE_NAME" \
        --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" "$PROJECT_DIR"
fi

if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "Immagine '$IMAGE_NAME' non trovata. Costruiscila con: bash scripts/docker_shell.sh build" >&2
    exit 1
fi
image_user="$(docker image inspect "$IMAGE_NAME" --format '{{.Config.User}}')"
if [[ -n "$image_user" && "${image_user%%:*}" != "$(id -u)" ]]; then
    echo "ATTENZIONE: l'immagine e' costruita per l'UID ${image_user%%:*}, tu sei $(id -u): i file creati nel progetto non saranno tuoi." >&2
    echo "            Ricostruiscila con: bash scripts/docker_shell.sh build" >&2
fi

if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    used="$(docker inspect "$CONTAINER_NAME" --format '{{.Config.Image}}')"
    [[ "$used" == "$IMAGE_NAME" ]] || echo "NOTA: il container '$CONTAINER_NAME' usa l'immagine '$used', non '$IMAGE_NAME' (vedi docs/installazione.md)." >&2
    if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
        echo "Avvio del container $CONTAINER_NAME..."
        docker start "$CONTAINER_NAME" >/dev/null
    fi
    exec docker exec -it "$CONTAINER_NAME" bash
fi

# --- creazione del container ---
run_args=(
    --name "$CONTAINER_NAME"
    --network host                       # la rete dell'host: FRI (UDP 30200) verso il KUKA, ponte della camera, Ollama, tunnel GraspGen
    --ipc host                           # memoria condivisa dell'host: DDS passa le immagini della camera senza il limite di 64 MB di /dev/shm
    -v "$PROJECT_DIR":/workspace         # il codice resta sull'host; il container si puo' ricreare senza perdere nulla
)
if [[ -d /mnt/wslg ]]; then              # WSL2: finestre tramite WSLg
    run_args+=(-e DISPLAY="${DISPLAY:-:0}" -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
               -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -e PULSE_SERVER=/mnt/wslg/PulseServer
               -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg)
    where="WSL2 (finestre via WSLg)"
else                                     # Linux nativo: X11 dell'host
    run_args+=(-e DISPLAY="${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix)
    where="Linux nativo (X11: se le finestre non si aprono, sull'host 'xhost +local:')"
fi
if [[ "${USB_DEVICES:-0}" == "1" ]]; then  # camera RealSense o adattatori USB collegati a questo PC (Linux nativo, o usbipd attach)
    run_args+=(-v /dev:/dev --device-cgroup-rule 'c 81:* rmw' --device-cgroup-rule 'c 189:* rmw')
    where="$where, dispositivi USB e video passati al container"
fi

echo "Creazione del container $CONTAINER_NAME dall'immagine $IMAGE_NAME: $where; progetto in /workspace."
exec docker run -it "${run_args[@]}" "$IMAGE_NAME" bash
