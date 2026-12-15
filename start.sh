#!/bin/bash
set -e
source ./common.sh "$@"

# ---------------------------------------------------------------------------
# Image resolution.
# - Tags that move with new images (<distro>-latest, <major>.x.x-<distro>,
#   <major>.<minor>.x-<distro>, and the older latest and <major>.<minor>.x):
#   pull, then pin the digest in the .env file (VERSION_TAG=<tag>@sha256:<digest>).
#   The next starts use this image. To update, run './start.sh <tag>' again.
# - Other tags and pinned images: prefer the local image, pull only if missing.
# ---------------------------------------------------------------------------
if [ "$USE_PRIVATE_REGISTRY" = "true" ]; then
  echo "NOTE: You are using a private registry. Make sure you have authenticated first:"
  echo "  echo \"<deploy-token>\" | docker login code.b-robotized.com:5050 -u ctrlx --password-stdin"
  echo ""
fi

if [[ -z "$IMAGE_DIGEST" && ( "$VERSION_TAG" == latest || "$VERSION_TAG" == *-latest || "$VERSION_TAG" =~ ^[0-9]+\.([0-9]+|x)\.x(-[a-z]+)?$ ) ]]; then
  echo "Image tag '${VERSION_TAG}' changes with new images. Pulling '${IMAGE_URL_FULL}'..."
  docker pull "${IMAGE_URL_FULL}"
  DIGEST=$(docker image inspect --format '{{range .RepoDigests}}{{println .}}{{end}}' "${IMAGE_URL_FULL}" \
    | sed -n "s|^${IMAGE_REPO}@||p" | head -n 1)
  if [ -z "$DIGEST" ]; then
    echo "ERROR: Cannot read the digest of '${IMAGE_URL_FULL}'."
    exit 1
  fi
  PINNED="${VERSION_TAG}@${DIGEST}"
  if grep -q '^VERSION_TAG=' "$ENV_FILE"; then
    sed -i "s|^VERSION_TAG=.*|VERSION_TAG=${PINNED}|" "$ENV_FILE"
  else
    echo "VERSION_TAG=${PINNED}" >> "$ENV_FILE"
  fi
  echo "Pinned the image in ${ENV_FILE}: VERSION_TAG=${PINNED}"
  echo "To update the image later, run: ./start.sh ${VERSION_TAG}"
  # shellcheck source=/dev/null
  source ./common.sh "$PINNED"
elif ! docker image inspect "${IMAGE_URL_FULL}" > /dev/null 2>&1; then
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
