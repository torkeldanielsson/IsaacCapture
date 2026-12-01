<!--
SPDX-FileCopyrightText: Copyright (c) 2026 Voysys AB
SPDX-License-Identifier: MIT
-->

# Isaac Teleop over Voysys Oden

This fork of [Isaac Capture](https://github.com/NVIDIA/IsaacCapture) runs Isaac
Teleop against a robot on another network, over Wi-Fi, cellular (4G/5G), or
Starlink. One
[Voysys Oden](https://voysys.se) link carries the robot's cameras to the operator,
the operator's commands to the robot, and the robot's state back.

![One Oden link carries the robot's cameras to the operator, the operator's commands to the robot, and the robot's state back](docs/oden/01-overview.png)

- **The robot's cameras in camera_viz.** A camera_viz source, `type: oden`, reads
  each camera straight from OdenVR's GPU memory, with no second encode or decode.
- **Any ROS 2 topic or ZMQ stream, both ways.** Two small bridges,
  [teleop_oden](examples/teleop_oden/README.md), carry Isaac's teleop topics to the
  robot and its joint states back, through Oden Control Pipeline (OCP).
- **Every command is checked on the robot** (see [Safety](#safety)).

Oden needs nothing beyond its nightly build. The additions in this fork are MIT
licensed; the rest of Isaac Capture keeps its own licences.

## Runtime topology (host vs. containers)

Every process, port, socket, and required Docker flag at a glance:

![Runtime topology: Host OS processes (Oden Streamer, OdenVR, camera_viz) and Docker containers (robot_bridge, operator_bridge, Isaac teleop_ros2) with required ports, Unix sockets, and container flags](docs/oden/02-runtime-topology.png)

> **Container rules of thumb:**
> - **Both bridges need `--net=host`** because Oden's OCP plugin binds to `127.0.0.1` (`:4000` on the robot, `:4001` on the workstation).
> - **Both ROS 2 containers need `--ipc=host`** when using default FastDDS (without it, FastDDS shared memory silently drops 100 % of messages). Alternatively, pass `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` or `-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4` to both containers.
> - **If `camera_viz` runs in a container** while OdenVR runs on the host, pass `--gpus all --ipc=host -v /tmp:/tmp` (mount `/tmp`, not `/tmp/oden_0`, so reconnects survive OdenVR restarts).

## Getting started

You need:

- **Robot:** an NVIDIA Jetson (JetPack 5, 6 or 7) or an Ubuntu PC, with Docker.
- **Workstation:** Ubuntu 24.04 with an NVIDIA GPU, the CUDA toolkit
  (`sudo apt install cuda-toolkit` from NVIDIA's repository) and Docker.
- **An account on the Voysys US Portal:** [portal.us.voysys.dev](https://portal.us.voysys.dev).
  **This guide requires the US Portal** — email `torkel@voysys.se` to be invited.

Install Oden Streamer (which includes the OCP plugin) on the robot and OdenVR on
the workstation from [portal.us.voysys.dev](https://portal.us.voysys.dev):

1. **Robot (`oden-streamer-us`):** In the portal, open **Vehicles → Add vehicle**
   (or `POST /api/v1/vehicles`) and run the generated one-line activation command
   on the robot. It configures the apt repository, installs `oden-streamer-us`
   (including `libocp.so`), and activates the robot's licence.
2. **Workstation (`oden-vr-us`):** In the portal, open **Downloads → Create setup line**
   and run it on the workstation to configure the apt repository, then install and
   activate OdenVR with an operator licence from **Licenses** (or `POST /api/v1/licenses`):

```bash
# workstation
sudo apt-get update && sudo apt-get install -y oden-vr-us
oden-vr-us --activate YOUR-ODENVR-KEY
```

> **Important:** You **must** use the US Portal ([portal.us.voysys.dev](https://portal.us.voysys.dev))
> for this guide. If you do not have an account yet, email `torkel@voysys.se` to
> be invited.

Get this fork on both machines and start Oden with its two ready-made projects.
The robot's project sends a test camera to the workstation on UDP port 47000, so
the workstation needs an address the robot can reach, with that port open. Stop
the robot's background `oden-streamer-us` service before running a project file
manually; on the workstation, one line turns on OCP, and the project receives the
camera, shares it with camera_viz and runs OdenVR at 90 Hz:

```bash
git clone -b oden https://github.com/torkeldanielsson/IsaacCapture.git && cd IsaacCapture
# robot, with the workstation's address
sudo systemctl stop oden-streamer-us
sed 's/OPERATOR_IP/192.168.1.20/' examples/teleop_oden/oden/robot.vproj > ~/robot.vproj
oden-streamer-us --headless --project ~/robot.vproj
# workstation
mkdir -p ~/.config/oden/OdenVR
echo 'config : { disabled : false; };' > ~/.config/oden/OdenVR/libocp_2de7c4c4-8cb6-48f1-a59d-bc3007d9df22.conf
oden-vr-us --headless --project $PWD/examples/teleop_oden/oden/operator.vproj
```

Both run without a window. A windowed OdenVR follows the screen: when the screen
blanks, it slows to about one frame a second, and the robot stops taking commands.
For real cameras, more cameras or more links, see
[Oden projects](examples/teleop_oden/README.md#oden-projects).

Then show the camera in camera_viz. The first setup builds Isaac Capture from the
checkout, with Isaac's build dependencies:

```bash
examples/camera_viz/camera_viz.sh setup --build-from-source
examples/camera_viz/camera_viz.sh run examples/camera_viz/configs/oden.yaml --mode window
```

![camera_viz showing a test camera from an Oden Streamer, read from OdenVR's GPU texture export](docs/oden/07-camera-viz-window.png)

For commands, start the bridges from the same checkout, on both machines:

```bash
docker build -f examples/teleop_oden/Dockerfile -t teleop_oden .
# on the robot; on the workstation, the same with operator_bridge
docker run --rm --net=host --ipc=host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  teleop_oden python3 -m isaaccapture_examples.teleop_oden.robot_bridge \
  --ros-args -p config:=/opt/teleop_oden/config/teleop_ros2.yaml
```

Run Isaac's `teleop_ros2` with the same `-e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
as the bridges. Without it, its topics also reach the robot directly over the
network, past every check below. Its topics then appear on the robot, and the
robot's `/joint_states` on the workstation. Without a headset, `teleop_ros2` can
replay recorded input; the [teleop_oden README](examples/teleop_oden/README.md#without-a-headset)
shows how. One YAML file lists what crosses, so your own topics can go too:

```yaml
to_robot:
  - topic: /xr_teleop/ee_poses
    precision: 0.0001        # floats rounded to 0.1 mm
  - topic: /my_robot/gripper_cmd
to_operator:
  - topic: /joint_states
```

The [teleop_oden README](examples/teleop_oden/README.md) covers ZMQ, headsets and
every setting.

## Alternative: running Oden in Docker (including Jetson Argus cameras)

Both `oden-streamer-us` and `oden-vr-us` can also run in GPU-enabled Docker
containers instead of being installed directly on the host OS. The US Portal
currently distributes apt packages rather than prebuilt images, so build a thin
image on each machine using the apt credentials from [portal.us.voysys.dev](https://portal.us.voysys.dev)
(`/etc/apt/auth.conf.d/oden-vr-us.conf` and `/etc/apt/keyrings/oden-vr-us.gpg`).

### Robot (`oden-streamer-us` on Jetson, with Argus / MIPI CSI / GMSL2)

Match the container's Ubuntu base and US Portal apt component to the host JetPack
release (e.g. `ubuntu:22.04` + `stable jetpack6` for JetPack 6; `ubuntu:24.04` +
`stable jetpack7` for JetPack 7):

```dockerfile
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

RUN printf '/usr/lib/aarch64-linux-gnu/nvidia\n/usr/lib/aarch64-linux-gnu/tegra\n/usr/lib/aarch64-linux-gnu/tegra-egl\n' \
      > /etc/ld.so.conf.d/nvidia-tegra.conf && \
    echo '/usr/local/cuda/lib64' > /etc/ld.so.conf.d/cuda.conf

# libgles2 is required for libnvargus.so and nvarguscamerasrc inside a container
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates gnupg libgles2 \
      gstreamer1.0-plugins-base gstreamer1.0-plugins-good && \
    rm -rf /var/lib/apt/lists/*

COPY oden-vr-us.gpg /etc/apt/keyrings/oden-vr-us.gpg
COPY oden-vr-us.conf /etc/apt/auth.conf.d/oden-vr-us.conf
RUN chmod 600 /etc/apt/auth.conf.d/oden-vr-us.conf && \
    echo 'deb [arch=arm64 signed-by=/etc/apt/keyrings/oden-vr-us.gpg] https://portal.us.voysys.dev/apt stable jetpack6' \
      > /etc/apt/sources.list.d/oden-vr-us.list && \
    apt-get update && apt-get install -y --no-install-recommends oden-streamer-us && \
    rm -rf /var/lib/apt/lists/* /etc/apt/auth.conf.d/oden-vr-us.conf /etc/apt/sources.list.d/oden-vr-us.list

ENTRYPOINT ["oden-streamer-us"]
```

First check the sensor ID and native mode of your Argus camera on the host:

```bash
gst-launch-1.0 nvarguscamerasrc sensor-id=0 num-buffers=2 ! fakesink
```

Update `pipeline` in `~/robot.vproj` to match the reported mode (e.g.
`nvarguscamerasrc sensor-id=0 ! video/x-raw(memory:NVMM), width=2560, height=1984, framerate=30/1 ! nvvidconv ! video/x-raw, format=RGBA, width=1280, height=720`),
then activate once and run:

```bash
mkdir -p ~/.config/oden-streamer
# activate once (mount /run/udev so Oden can read the host disk serial)
docker run --rm --runtime nvidia --net=host \
  -v /run/udev:/run/udev:ro \
  -v ~/.config/oden-streamer:/root/.config/oden \
  oden-streamer-us --activate YOUR-VEHICLE-KEY

# run headless with Argus camera access via host nvargus-daemon
docker run --rm --runtime nvidia --net=host \
  -v /etc/nv_tegra_release:/etc/nv_tegra_release:ro \
  -v /tmp:/tmp \
  -v /run/udev:/run/udev:ro \
  -v ~/.config/oden-streamer:/root/.config/oden \
  -v ~/robot.vproj:/project/robot.vproj:ro \
  oden-streamer-us --headless --project /project/robot.vproj
```

> **Why each mount is required for Argus in Docker:**
> - `-v /etc/nv_tegra_release:/etc/nv_tegra_release:ro` lets Oden pick the Argus ABI matching the host L4T release.
> - `-v /tmp:/tmp` exposes `/tmp/argus_socket` to the host's `nvargus-daemon` (mount `/tmp`, not the socket file alone, so it survives daemon restarts).
> - `libgles2` in the image provides `libGLESv2.so.2`, without which both `libnvargus.so` and GStreamer's `nvarguscamerasrc` fail to load.
> - `-v /run/udev:/run/udev:ro` lets Oden's license check read the host disk serial inside the container.

### Workstation (`oden-vr-us` on Ubuntu 24.04)

Install `nvidia-container-toolkit` on the workstation and build the `oden-vr-us` image:

```dockerfile
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates gnupg && \
    rm -rf /var/lib/apt/lists/*

COPY oden-vr-us.gpg /etc/apt/keyrings/oden-vr-us.gpg
COPY oden-vr-us.conf /etc/apt/auth.conf.d/oden-vr-us.conf
RUN chmod 600 /etc/apt/auth.conf.d/oden-vr-us.conf && \
    echo 'deb [arch=amd64 signed-by=/etc/apt/keyrings/oden-vr-us.gpg] https://portal.us.voysys.dev/apt stable main' \
      > /etc/apt/sources.list.d/oden-vr-us.list && \
    apt-get update && apt-get install -y --no-install-recommends oden-vr-us && \
    rm -rf /var/lib/apt/lists/* /etc/apt/auth.conf.d/oden-vr-us.conf /etc/apt/sources.list.d/oden-vr-us.list

ENTRYPOINT ["oden-vr-us"]
```

Enable OCP in `~/.config/oden/OdenVR/libocp_2de7c4c4-8cb6-48f1-a59d-bc3007d9df22.conf`
and run `oden-vr-us` as your host user so `/tmp/oden_0` is writable by `camera_viz`:

```bash
mkdir -p ~/.config/oden/OdenVR
echo 'config : { disabled : false; };' > ~/.config/oden/OdenVR/libocp_2de7c4c4-8cb6-48f1-a59d-bc3007d9df22.conf

# activate once
docker run --rm --user $(id -u):$(id -g) -e HOME=/home/oden \
  --gpus all --net=host \
  -v /run/udev:/run/udev:ro \
  -v ~/.config/oden:/home/oden/.config/oden \
  oden-vr-us --activate YOUR-ODENVR-KEY

# run headless with NVIDIA EGL + CUDA IPC export on /tmp/oden_0
docker run --rm --user $(id -u):$(id -g) -e HOME=/home/oden \
  --gpus all --net=host --ipc=host \
  -v /tmp:/tmp \
  -v /run/udev:/run/udev:ro \
  -v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro \
  -v ~/.config/oden:/home/oden/.config/oden \
  -v $PWD/examples/teleop_oden/oden/operator.vproj:/project/operator.vproj:ro \
  oden-vr-us --headless --project /project/operator.vproj
```

> **Why each flag is required for `oden-vr-us` in Docker:**
> - `-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:...:ro` is required for headless NVIDIA EGL inside Ubuntu 24.04 containers (without it, EGL falls back to Mesa `llvmpipe` software rendering and CUDA IPC export is unavailable).
> - `--user $(id -u):$(id -g)` ensures `/tmp/oden_0` is owned by your user instead of `root`, so a non-root `camera_viz` on the host can connect.
> - `--ipc=host -v /tmp:/tmp` shares the CUDA IPC socket and memory namespace with `camera_viz`.

## Verify step by step

Check each layer before moving to the next — this isolates any setup issue in seconds:

1. **Robot Oden Streamer + OCP** (on the robot):
   ```bash
   ss -tlnp | grep 4000
   ```
   Expect `127.0.0.1:4000` listening (`Oden Streamer`).
2. **Workstation OdenVR + OCP + CUDA IPC export** (on the workstation):
   ```bash
   ss -tlnp | grep 4001 && ls -l /tmp/oden_0
   ```
   Expect `127.0.0.1:4001` listening (`OdenVR`), `/tmp/oden_0` socket present, and `Video: first picture from NVDEC` in OdenVR's log.
3. **Video in `camera_viz`** (on the workstation):
   Run `camera_viz.sh run examples/camera_viz/configs/oden.yaml --mode window`.
   Expect `[oden] /tmp/oden_0: 1280x720 NV12`, `[oden] streaming`, and `missed 0`.
4. **10-second ROS 2 bridge smoke test** (before building the 4 GB `teleop_ros2` image):
   - In `robot_bridge` logs, expect `connected to OCP at 127.0.0.1:4000`, `OCP fault cleared`, and `peer bridge session <id>`.
   - In `operator_bridge` logs, expect `connected to OCP at 127.0.0.1:4001`, `sending to OCP vehicle '...'`, and `peer bridge session <id>`.
   - Publish one `/xr_teleop/ee_poses` message on the workstation and echo it on the robot:
     ```bash
     # robot
     docker run --rm --net=host --ipc=host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
       teleop_oden ros2 topic echo --once /xr_teleop/ee_poses
     # workstation
     docker run --rm --net=host --ipc=host -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
       teleop_oden ros2 topic pub --rate 10 /xr_teleop/ee_poses \
       teleop_ros2_interfaces/msg/NamedPoseArray \
       "{name: ['right_hand'], pose: [{position: {x: 0.5, y: -0.25, z: 1.0}, orientation: {w: 1.0}}], is_valid: [true]}"
     ```
   - Inspect live rates, latency, faults, and bandwidth anytime with `-p stats_file:=/tmp/stats.jsonl` or `ros2 topic echo /oden_teleop/status`.

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `Another Oden Streamer instance is running` | `oden-streamer-us.service` (or `oden-streamer.service`) is already active | `sudo systemctl stop oden-streamer-us` (or `oden-streamer`) before running manually |
| Port `4001` not listening on workstation | OCP plugin is still disabled, or config was written to `/var/lib/oden/OdenVR/` instead of user dir | Write `config : { disabled : false; };` to `~/.config/oden/OdenVR/libocp_2de7c4c4-8cb6-48f1-a59d-bc3007d9df22.conf` (use `/var/lib/oden/OdenVR/` only when running as root) |
| Bridges connect to OCP, `OCP fault cleared`, but **0 ROS 2 messages** cross | One container is missing `--ipc=host` (FastDDS `/dev/shm` silently drops messages across IPC namespaces) | Pass `--net=host --ipc=host` to **both** `teleop_ros2` and `teleop_oden`, or pass `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` to both |
| `teleop_ros2` uses CycloneDDS (`rmw_cyclonedds_cpp`) | RMW mismatch with bridge | Pass `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` to both (`teleop_oden` ships `rmw_cyclonedds_cpp`) |
| `camera_viz` in Docker stops getting frames after OdenVR restarts | Single socket file `-v /tmp/oden_0:/tmp/oden_0` was mounted instead of the directory | Mount `-v /tmp:/tmp` along with `--gpus all --ipc=host` |
| Robot stops taking commands when workstation monitor sleeps | OdenVR was started windowed instead of `--headless` | Run `oden-vr --headless --project ...` |
| `teleop_ros2` Docker build fails on `VERSION` or `download_cloudxr_runtime_sdk.sh` | Built from a directory without `.git` (e.g. downloaded tarball) | Build from a full `git clone` checkout |
| Containerized Oden fails activation with `/run/udev is missing` | Container cannot read the host disk serial | Mount `-v /run/udev:/run/udev:ro` |
| Containerized `oden-streamer-us` logs `no element "nvarguscamerasrc"` or `Failed to load libnvargus.so: libGLESv2.so.2` | `libgles2` is missing from the Jetson container image (or `/etc/nv_tegra_release` / `/tmp` not mounted) | Install `libgles2` in the image and mount `-v /etc/nv_tegra_release:/etc/nv_tegra_release:ro -v /tmp:/tmp` |
| Containerized `oden-vr-us --headless` falls back to Mesa `llvmpipe` or `camera_viz` sees no frames on `/tmp/oden_0` | Missing `10_nvidia.json` EGL vendor file, or `/tmp/oden_0` is owned by `root` (`0755`) | Mount `-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro` and run with `--user $(id -u):$(id -g) -e HOME=/home/oden` |

## Safety

![Every command is checked on the robot: each message stands on its own, commands are checked for age, faults stop commands, and the robot's config decides which topics get through](docs/oden/03-command-path.png)

**The operator sees the present.** When the network gets worse, Oden lowers the
picture quality and keeps the video current.

**Every command is checked against the video it was based on.** The Streamer puts
an authenticated time stamp in the video, and OdenVR returns it with the commands
the operator gives while watching. The robot knows how long the loop from the
camera to the command took, and drops the command when it took more than 500 ms,
which allows about 200 ms each way.

**Both ends know each other's health.** Every control message carries the health
of the whole link. While any fault is active, the robot passes no commands.

**Every message stands on its own.** Each message carries the full current command,
so a lost message has no effect on later ones.

**The robot has the last word.** Only topics in the robot's own config reach it, and
its controllers keep their own limits and emergency stop.

**A stopped bridge says nothing.** OCP keeps forwarding the last data a bridge
wrote, so each bridge acts only on data from a peer that is still running.

## Measured

A Jetson AGX Thor robot and an RTX 4070 workstation on an office network, Oden
nightly 0.26.1028 at both ends, and `teleop_ros2` replaying Isaac's recorded input:

![Command delay from Isaac to the robot: medians of 7–9 ms at 90 Hz](docs/oden/06-delay.png)

- Commands reach the robot 7–9 ms after Isaac publishes them (median, OdenVR at
  90 Hz). With AGX Orin and Xavier NX robots, the median was 13–19 ms.
- In controller mode, Isaac's topics add about 170 kbit/s to the uplink at 90 Hz.
  With several links, each link carries all of it.
- With 25 ms added each way and 1 % packet loss, delay rose by the 25 ms and
  nothing else changed.
- With two links, losing either one changed nothing.
- Stopping the operator side stopped commands within 10 ms, and OCP raised a fault
  within half a second.

Tested so far: camera_viz in a window, and `teleop_ros2` replaying recorded input.
Not yet tested: full XR sessions with a headset, and links over 5G.

## Links

- [teleop_oden README](examples/teleop_oden/README.md) and the
  [camera_viz Oden source](docs/source/references/camera_streaming.rst)
- [Isaac Capture](https://github.com/NVIDIA/IsaacCapture)
- [Oden documentation](https://docs.voysys.dev) and
  [nightlies](https://releases.voysys.dev/nightly/), including OdenVR for macOS
