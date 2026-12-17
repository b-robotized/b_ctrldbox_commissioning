# Running Containers

This document provides a detailed reference for running the commissioning container in all supported scenarios. For the standard quick-start walkthrough, see [SETUP_COMMMISSIONING.md](SETUP_COMMMISSIONING.md).

> **This repository only runs containers.** If you want to build your own container image based on the pre-built containers, see the [FAQ & Next Steps](FAQ_NEXT_STEPS.md).

---

## Table of Contents

1. [Configuration Reference](#1-configuration-reference)
2. [Running a Public Image (Default)](#2-running-a-public-image-default)
3. [Running a Private Image](#3-running-a-private-image)
4. [Running a Locally-Built Custom Image](#4-running-a-locally-built-custom-image)
5. [Container Lifecycle Scripts](#5-container-lifecycle-scripts)
6. [Troubleshooting](#6-troubleshooting)

---

## 1. Configuration Reference

All configuration is done through a single `.env` file. Copy `comissioning.env.example` and rename it (e.g., `commissioning.env`). The scripts read the first `*.env` file found in the repository root.

| Variable | Required | Default | Description |
|---|---|---|---|
| `ROBOT_TYPE` | Yes | `ur` | Your robot. Sets the default container name and, with a private registry, the image name. The public image has the packages of all robots. Supported: `ur`, `kuka`, `kassow`, `pssbl`, `dobot`, `fanuc`, `franka`, `kinova`, `yaskawa`. |
| `VERSION_TAG` | No | `jazzy-latest` | Image version tag. `start.sh` pins a moving tag with its digest (`<tag>@sha256:<digest>`). It must match the version of the b»controlled box apps on the ctrlX CORE. The argument of `./start.sh` overrides it. See [Image tags](#image-tags). |
| `HOST_NETWORK_INTERFACE` | Yes | _(empty)_ | The network interface on your PC connected to the `192.168.28.x` network. Use `ip addr` to find it. |
| `CONTAINER_MACVLAN_IP` | Yes | `192.168.28.202` | Static IP assigned to the container on the macvlan network. |
| `CONTAINER_NAME` | No | _(auto)_ | Override the container name. Defaults to `b-robotized-<ROBOT_TYPE>-commission`. |
| `USE_PRIVATE_REGISTRY` | No | _(empty)_ | Set to `true` only if b-robotized has provided you with a private image. See [Section 3](#3-running-a-private-image). |

---

## 2. Running a Public Image (Default)

This is the standard workflow described in [SETUP_COMMMISSIONING.md](SETUP_COMMMISSIONING.md). The public image is available without authentication:

```
code.b-robotized.com:5050/b_public/b_products/b_controlled_box/b-controlled-box-commissioning:<tag>
```

It contains the packages of all supported robots.

### Image tags

| Tag | ROS 2 | Content |
|---|---|---|
| `jazzy-latest` | Jazzy | Newest image (default) |
| `<major>.x.x-jazzy`, e.g. `2.x.x-jazzy` | Jazzy | Newest release of this major version |
| `<major>.<minor>.x-jazzy`, e.g. `2.3.x-jazzy` | Jazzy | Newest release of this minor version |
| `<version>-jazzy`, e.g. `2.3.0-jazzy` | Jazzy | This release |
| `lyrical-latest` | Lyrical | Newest image |
| `<major>.x.x-lyrical`, e.g. `2.x.x-lyrical` | Lyrical | Newest release of this major version |
| `<major>.<minor>.x-lyrical`, e.g. `2.3.x-lyrical` | Lyrical | Newest release of this minor version |
| `<version>-lyrical`, e.g. `2.3.0-lyrical` | Lyrical | This release |

Use the ROS 2 distribution and the version of the b»controlled box apps on your ctrlX CORE.
`<version>` is the version of the b»controlled box RT app without the build part, e.g. `2.3.0` for `2.3.0-4.x`.
Each tag names the ROS 2 distribution. Do not use tags without it (`latest`, `2.3.x`, `2.3.0-4.x`): they are from older releases and are Jazzy only.

### ROS 2 Lyrical

Use the Lyrical image when the ctrlX CORE runs the Lyrical apps (`b-controlled-box-rt-lyrical`, `ros2-base-lyrical`, ...).
The container and the ctrlX CORE must use the same ROS 2 distribution: Jazzy and Lyrical nodes do not work together.
For example, the Lyrical RT app does not accept a robot description from a Jazzy container.

1. Set the Lyrical tag in your `.env` file, for example:
   ```
   VERSION_TAG=lyrical-latest
   ```
   or a release, e.g. `VERSION_TAG=2.3.0-lyrical`. You can also give the tag as argument: `./start.sh lyrical-latest`.
2. Run `./start.sh`. On the first start it pulls the image and pins it with its digest (`VERSION_TAG=lyrical-latest@sha256:<digest>`), the same as for Jazzy.
3. To change between Jazzy and Lyrical, stop the container (`./stop.sh`) and start it with the other tag, e.g. `./start.sh jazzy-latest`. `start.sh` pins the new image.

The Lyrical image is based on Ubuntu 26.04. The workspace and the commissioning files are the same as in the Jazzy image.

### Steps

1. Configure your `.env` file with the correct `ROBOT_TYPE`. Set `VERSION_TAG` or leave it empty for `jazzy-latest`.
2. Run `./start.sh`, or `./start.sh <tag>` for another image version (e.g. `./start.sh 2.3.0-jazzy`).
   - Tags that change with new images or releases (`jazzy-latest`, `lyrical-latest`, `<major>.x.x-<distro>`, `<major>.<minor>.x-<distro>`): `start.sh` pulls the image and pins it in the `.env` file with its digest, e.g. `VERSION_TAG=jazzy-latest@sha256:<digest>`. The next starts use this image, also when a newer image exists. So the version does not change by itself.
   - Other tags are pulled only on the first run. Then the local image is used.
   - To update a pinned image, run `./start.sh <tag>`, e.g. `./start.sh jazzy-latest`. It pulls the newest image and pins it.
3. Run `./enter.sh` to open a shell in the container.
4. Run `./stop.sh` when finished.

---

## 3. Running a Private Image

If b-robotized has built a custom image specifically for your project, it will be hosted on a private registry. You will have received:

- A **deploy token** for read-only access.
- The **`ROBOT_TYPE`** name to use (e.g., `my-client-poc`).

### Steps

1. In your `.env` file, set:
   ```
   ROBOT_TYPE=my-client-poc
   VERSION_TAG=<tag provided by b-robotized>
   USE_PRIVATE_REGISTRY=true
   ```

2. Authenticate to the private registry (**one-time**, credentials are cached by Docker):
   ```bash
   echo "<deploy-token>" | docker login code.b-robotized.com:5050 -u ctrlx --password-stdin
   ```

3. Run `./start.sh` as normal. The image will be pulled from the private registry.

> **Note:** You only need to run `docker login` once. Docker caches the credentials in `~/.docker/config.json`. If the token expires, b-robotized will provide a new one.

---

## 4. Running a Locally-Built Custom Image

If you have built the image locally with the [b-controlled-box-commissioning](https://code.b-robotized.com/b_public/b_products/b_controlled_box/b-controlled-box-commissioning) repository, `start.sh` uses it without pulling from the registry.

### How it works

`build-image.sh` in that repository tags the image with the **public image path** and the tag of its ROS 2 sync, e.g.:

```
code.b-robotized.com:5050/b_public/b_products/b_controlled_box/b-controlled-box-commissioning:jazzy-20261116
```

This is the same path that `start.sh` checks for. Since the image already exists locally, the pull step is skipped.

### Steps

1. Build the image in the `b-controlled-box-commissioning` repository:
   ```bash
   cd b-controlled-box-commissioning/
   ./build-image.sh jazzy     # or: ./build-image.sh lyrical
   ```

2. Return to this repository and start the container with the tag that `build-image.sh` printed:
   ```bash
   ./start.sh jazzy-20261116
   ```
   Leave `USE_PRIVATE_REGISTRY` empty.

> **To revert to the upstream image:** Remove the local image with `docker rmi <image-tag>` and run `./start.sh` again. It will pull the official version from the registry.

---

## 5. Container Lifecycle Scripts

| Script | Purpose |
|---|---|
| `./start.sh [tag]` | Pulls the image (see [Image tags](#image-tags)), tags it, and starts the container via `docker compose up -d`. The optional tag overrides `VERSION_TAG`. |
| `./enter.sh` | Opens an interactive bash shell inside the running container. |
| `./stop.sh` | Stops and removes the container via `docker compose down`. |

The container is started in detached mode. You can open multiple terminals into the same container by running `./enter.sh` from separate terminal windows.

Inside the container, the ROS 2 environment is automatically sourced. You can immediately run `ros2` commands. For robot-specific launch instructions, see the `LAUNCH.md` file in the corresponding `workspaces/<robot>/` directory.

---

## 6. Troubleshooting

### "HOST_NETWORK_INTERFACE is not set"

You have not configured the `HOST_NETWORK_INTERFACE` variable in your `.env` file. Run `ip addr` on your host machine and look for the interface connected to the `192.168.28.x` subnet.

### "Image not found" / pull fails

- **Public image**: Check that the tag (`VERSION_TAG` or the argument of `./start.sh`) is in the [Image tags](#image-tags) table. Verify your internet connection.
- **Private image**: Make sure `USE_PRIVATE_REGISTRY=true` is set and that you have run `docker login` with valid credentials.

### "unauthorized: access forbidden" during pull

You are trying to pull a private image without authentication. Run:
```bash
echo "<deploy-token>" | docker login code.b-robotized.com:5050 -u ctrlx --password-stdin
```

### Container starts but cannot ping ctrlX CORE

- Verify the `HOST_NETWORK_INTERFACE` is correct.
- Verify the `CONTAINER_MACVLAN_IP` is not already in use on the network.
- Check that your host PC can ping `192.168.28.7` (the ctrlX CORE default IP) directly.
- See [SETUP_CTRLX.md](SETUP_CTRLX.md) and [SETUP_NTP_SERVER.md](SETUP_NTP_SERVER.md) for detailed network configuration.

### I want to force a fresh pull of the image

For a moving tag, run `./start.sh <tag>` (e.g. `./start.sh jazzy-latest`): it pulls the newest image and pins it.

For other tags, remove the cached local image first:
```bash
docker rmi <IMAGE_URL_FULL>
```
Then run `./start.sh` again. You can find the exact image URL by running `source ./common.sh && echo $IMAGE_URL_FULL`.
