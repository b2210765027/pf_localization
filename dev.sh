#!/usr/bin/env bash
# Build and run a ROS 1 Noetic + Gazebo dev container with working GUI on Ubuntu 24.04.
# Usage:
#   ./dev.sh build     # build the image (run once, or after editing the Dockerfile)
#   ./dev.sh start     # start the container in the background
#   ./dev.sh shell     # open a terminal inside it (run this in EACH new terminal you need)
#   ./dev.sh stop      # stop and remove the container
set -e

IMAGE_NAME="pf-noetic"
CONTAINER_NAME="pf_dev"
# Host folder that will hold our catkin workspace (persists between runs):
WS_DIR="$(pwd)/catkin_ws"

build() {
  docker build -t "$IMAGE_NAME" .
}

start() {
  mkdir -p "$WS_DIR/src"

  # Allow the container to draw windows on your screen
  xhost +local:root >/dev/null 2>&1 || true

  # Auto-pick graphics acceleration
  GPU_ARGS=""
  if command -v nvidia-smi >/dev/null 2>&1 && docker info 2>/dev/null | grep -qi nvidia; then
    GPU_ARGS="--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e NVIDIA_VISIBLE_DEVICES=all"
    echo "[dev.sh] Using NVIDIA GPU acceleration."
  elif [ -d /dev/dri ]; then
    GPU_ARGS="--device /dev/dri:/dev/dri"
    echo "[dev.sh] Using Intel/AMD GPU (/dev/dri)."
  else
    echo "[dev.sh] No GPU detected - Gazebo will use slower software rendering."
  fi

  docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true

  docker run -d \
    --name "$CONTAINER_NAME" \
    --net=host \
    --privileged \
    -e DISPLAY="$DISPLAY" \
    -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$WS_DIR":/catkin_ws \
    $GPU_ARGS \
    "$IMAGE_NAME" sleep infinity >/dev/null

  echo "[dev.sh] Container '$CONTAINER_NAME' is running."
  echo "[dev.sh] Open a shell with:  ./dev.sh shell"
}

shell() {
  docker exec -it "$CONTAINER_NAME" bash
}

stop() {
  docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
  echo "[dev.sh] Stopped."
}

case "${1:-}" in
  build) build ;;
  start) start ;;
  shell) shell ;;
  stop)  stop ;;
  *) echo "Usage: ./dev.sh {build|start|shell|stop}" ;;
esac
