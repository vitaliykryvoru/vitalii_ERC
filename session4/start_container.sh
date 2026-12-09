#!/bin/bash

set -e

CONTAINER_NAME="intelligent-robotics"
IMAGE_NAME="intelligent-robotics:humble"
WORKSPACE="$HOME/ir_ws"

: "${DISPLAY:?DISPLAY is not set}"
: "${XAUTHORITY:?XAUTHORITY is not set}"


if [ ! -r "$XAUTHORITY" ]; then
    echo "Error: Cannot read XAUTHORITY file: $XAUTHORITY"
    exit 1
fi


docker run --rm -it \
    --name "$CONTAINER_NAME" \
    -e DISPLAY="$DISPLAY" \
    -e XAUTHORITY="$XAUTHORITY" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$XAUTHORITY:$XAUTHORITY:ro" \
    --device=/dev/dri \
    -v "$WORKSPACE:/home/student/ir_ws" \
    "$IMAGE_NAME"