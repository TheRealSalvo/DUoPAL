#!/bin/bash
# From the Robotics Lab course ros2_docker_scripts. Modified 2026 by Salvatore Attanasio (DUoPAL).

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

if [[ ( $@ == "--help") ||  $@ == "-h" || $# -eq 0 ]]
then
	echo "Usage: $0 IMAGE_NAME"
	exit 0
fi

RENDER_GID=$(getent group render | cut -d: -f3)
RENDER_GID=${RENDER_GID:-110}

docker build -t $1 -f "$SCRIPT_DIR/Dockerfile" \
	--build-arg USER_ID=$(id -u) --build-arg GROUP_ID=$(id -g) --build-arg RENDER_GID=$RENDER_GID \
	"$SCRIPT_DIR"
