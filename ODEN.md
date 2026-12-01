<!--
SPDX-FileCopyrightText: Copyright (c) 2026 Voysys AB
SPDX-License-Identifier: MIT
-->

# Isaac Teleop over Voysys Oden

This fork of [Isaac Capture](https://github.com/NVIDIA/IsaacCapture) runs Isaac
Teleop against a robot on another network, over Wi-Fi, 4G/5G or the internet. One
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

```mermaid
flowchart TB
    subgraph ROBOT["Robot (Jetson or Ubuntu PC)"]
        subgraph R_HOST["Host OS"]
            CAM["Cameras / GStreamer<br/>Argus, V4L2, RTSP, test"]
            STR["oden-streamer-us --headless<br/>NVENC + OCP TCP 127.0.0.1:4000"]
            CAM -->|"NVMM / RGBA"| STR
        end
        subgraph R_CONT["Docker (--net=host --ipc=host)"]
            RB["robot_bridge<br/>ROS 2 LOCALHOST / ZMQ"]
            CTRL["Robot controllers<br/>arms, hands, /joint_states"]
            RB -->|"commands"| CTRL
            CTRL -->|"/joint_states"| RB
        end
        STR <-->|"OCP TCP 127.0.0.1:4000"| RB
    end

    subgraph WS["Operator Workstation (Ubuntu 24.04 + NVIDIA GPU)"]
        subgraph W_HOST["Host OS"]
            VR["oden-vr-us --headless (90 Hz)<br/>NVDEC + OCP TCP 127.0.0.1:4001<br/>CUDA IPC export /tmp/oden_0"]
            CV["camera_viz (type: oden)<br/>Host or Docker:<br/>--gpus all --ipc=host -v /tmp:/tmp"]
            VR -->|"GPU CUDA IPC /tmp/oden_0"| CV
        end
        subgraph W_CONT["Docker (--net=host --ipc=host)"]
            OB["operator_bridge<br/>ROS 2 LOCALHOST / ZMQ"]
            TR["Isaac teleop_ros2<br/>XR headset or MCAP replay"]
            TR -->|"/xr_teleop/*"| OB
            OB -->|"/joint_states"| TR
        end
        VR <-->|"OCP TCP 127.0.0.1:4001"| OB
    end

    STR -->|"Oden link (UDP 47000)<br/>H.265 video + robot state"| VR
    VR -->|"Oden link (UDP 47000)<br/>commands + video timestamp"| STR
```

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
