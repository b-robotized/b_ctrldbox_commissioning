#!/bin/bash
set -e
source ./common.sh "$@"

# ---------------------------------------------------------------------------
# Image resolution. Tags that move to each new image or release (*-latest, latest,
# <major>.<minor>.x[-<distro>]) are pulled on each start; without network the
# local image is used. Other tags: prefer a local image, pull only if missing.
# ---------------------------------------------------------------------------
if [ "$USE_PRIVATE_REGISTRY" = "true" ]; then
  echo "NOTE: You are using a private registry. Make sure you have authenticated first:"
  echo "  echo \"<deploy-token>\" | docker login code.b-robotized.com:5050 -u ctrlx --password-stdin"
  echo ""
fi

IMAGE_LOCAL=$(docker images -q "${IMAGE_URL_FULL}" 2> /dev/null)
if [[ "$VERSION_TAG" == latest || "$VERSION_TAG" == *-latest || "$VERSION_TAG" =~ ^[0-9]+\.[0-9]+\.x(-[a-z]+)?$ ]]; then
  echo "Image tag '${VERSION_TAG}' changes with each release. Pulling '${IMAGE_URL_FULL}'..."
  if ! docker pull "${IMAGE_URL_FULL}"; then
    if [ -z "$IMAGE_LOCAL" ]; then
      echo "ERROR: Cannot pull '${IMAGE_URL_FULL}' and there is no local image."
      exit 1
    fi
    echo "WARNING: Pull failed. Using the local image '${IMAGE_URL_FULL}'."
  fi
elif [ -z "$IMAGE_LOCAL" ]; then
  echo "Image '${IMAGE_URL_FULL}' not found locally. Pulling from registry..."
  docker pull "${IMAGE_URL_FULL}"
else
  echo "Image '${IMAGE_URL_FULL}' found locally. Using the local image (skipping pull)."
fi

# Re-tag the image to a uniform local name used by docker-compose.
docker tag ${IMAGE_URL_FULL} ${IMAGE_TAG_FINAL}

echo "Starting the ROS container environment..."
echo "  From URL:      $IMAGE_URL_FULL"
echo "  .env file:     $ENV_FILE"
echo "  Re-tagged to:  $IMAGE_TAG_FINAL"
echo "  Container:     $CONTAINER_NAME"
docker compose --env-file $ENV_FILE up -d

echo ""
echo "Environment is up and running!"
echo "To access the container shell, run: ./enter.sh"
