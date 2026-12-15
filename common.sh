#!/bin/bash
set -e

# ---------------------------------------------------------------------------
# common.sh -- Shared configuration for all container lifecycle scripts.
#
# Reads the .env file, validates required variables, and exports the image
# and container names used by start.sh, enter.sh, stop.sh, and docker-compose.
# ---------------------------------------------------------------------------

if ls *.env 1> /dev/null 2>&1; then
  ENV_FILE=$(find *.env)
  source <(grep -v '^#' $ENV_FILE)
else
  echo "ERROR: Configuration file '*.env' not found."
  echo "Please copy 'comissioning.env.example' to '<your-name>.env' and fill in your details."
  exit 1
fi

if [ -z "$HOST_NETWORK_INTERFACE" ]; then
    echo "ERROR: HOST_NETWORK_INTERFACE is not set in your .env file."
    echo "Please define the HOST_NETWORK_INTERFACE variable."
    echo "This is the network interface on your computer that is connected to the 192.168.28.x network."
    echo "Run 'ip addr' in your terminal to find this. Look for an interface with an IP in that range."
    exit 1
fi

# --- Image version ---
# Order: the argument of start.sh (e.g. './start.sh 2.3.0-jazzy'), VERSION_TAG in the
# .env file, then 'jazzy-latest' (the newest ROS 2 Jazzy image).
# Tags of the public image:
#   <distro>-latest              newest image, e.g. jazzy-latest, lyrical-latest
#   <major>.x.x-<distro>         newest release of a major version, e.g. 2.x.x-jazzy
#   <major>.<minor>.x-<distro>   newest release of a minor version, e.g. 2.3.x-lyrical
#   <version>-<distro>           one release, e.g. 2.3.0-jazzy
# The image version must match the version of the b»controlled box apps on the ctrlX CORE.
# start.sh pins a tag that moves with new images to its digest in the .env file, e.g.
# VERSION_TAG=jazzy-latest@sha256:<digest>. Then the image does not change by itself.
export VERSION_TAG=${1:-${VERSION_TAG:-jazzy-latest}}

# --- Determine the container registry URL ---
# By default, the public image with the packages of all robots is used. If you have
# been provided a private image and an access token by b-robotized, set
# USE_PRIVATE_REGISTRY=true in your .env file and authenticate with
#
# echo "<deploy-token>" | docker login code.b-robotized.com:5050 -u ctrlx --password-stdin
#
# before running start.sh.
IMAGE_PUBLIC="code.b-robotized.com:5050/b_public/b_products/b_controlled_box/b-controlled-box-commissioning"
IMAGE_REGISTRY_URL_PRIVATE="code.b-robotized.com:5050/b-controlled-box/releases"

if [ "$USE_PRIVATE_REGISTRY" = "true" ]; then
  export IMAGE_NAME=${ROBOT_TYPE}-commission
  export IMAGE_REPO=${IMAGE_REGISTRY_URL_PRIVATE}/${IMAGE_NAME}
else
  export IMAGE_NAME=b-controlled-box-commissioning
  export IMAGE_REPO=${IMAGE_PUBLIC}
fi
if [[ "$VERSION_TAG" == *@sha256:* ]]; then
  # Pinned image: <tag>@sha256:<digest>
  export IMAGE_DIGEST=${VERSION_TAG#*@}
  export IMAGE_URL_FULL=${IMAGE_REPO}@${IMAGE_DIGEST}
  export IMAGE_TAG_FINAL=b-robotized/${IMAGE_NAME}:${VERSION_TAG%%@*}-${IMAGE_DIGEST:7:12}
else
  export IMAGE_DIGEST=
  export IMAGE_URL_FULL=${IMAGE_REPO}:${VERSION_TAG}
  export IMAGE_TAG_FINAL=b-robotized/${IMAGE_NAME}:${VERSION_TAG}
fi

if [ -z "$CONTAINER_NAME" ]; then
    export CONTAINER_NAME=b-robotized-${ROBOT_TYPE}-commission
fi
