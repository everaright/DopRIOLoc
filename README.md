# DopRIOLoc

**4D mmWave Radar-Inertial Odometry — Frontend for Relocalization**

DopRIOLoc is the odometry frontend that fuses a 4D mmWave radar with an IMU to produce drift-bounded 6-DOF odometry and the corresponding radar point cloud. It is designed to feed a prior-map localization backend — [**RaLiLoc2**](https://github.com/everaright/RaLiLoc2) — for relocalization against a prebuilt LiDAR map.

> ROS package name: `doprio`. Repo / project name: **DopRIOLoc**.

---

## Overview

DopRIOLoc is the **frontend** in a two-stage relocalization pipeline:

```text
┌──────────────┐   /doprio/odometry   ┌─────────────────────┐
│  DopRIOLoc   │ ───────────────────▶ │                     │
│  (frontend)  │   /doprio/points     │   RaLiLoc2 backend  │──▶ /odom_correct_0
└──────────────┘ ───────────────────▶ │   (prior-map ICP)   │
                                      └─────────────────────┘
```

- **DopRIOLoc (this repo)** — ESKF radar-inertial odometry; publishes odometry and radar points in the body frame.
- **RaLiLoc2 (backend)** — registers the radar scan against a prior LiDAR map and publishes a corrected odometry in the map frame.

DopRIOLoc itself does not need the prior map; it only provides the odometry and radar geometry that the backend consumes.

---

## Dependencies

### Environment

- **Ubuntu 20.04**
- **ROS Noetic**
- Git and the standard C++ build toolchain

### Required libraries and ROS packages

- Eigen3, OpenCV, PCL, Boost, fmt, TBB, OpenMP
- Sophus — bundled under `third_party/` (header-only 1.22.10)

Install the dependencies:

```bash
sudo apt update

sudo apt install -y \
  git build-essential \
  ros-noetic-catkin \
  ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge \
  ros-noetic-image-transport ros-noetic-rosbag ros-noetic-tf \
  libeigen3-dev libopencv-dev libpcl-dev libboost-all-dev \
  libfmt-dev libtbb-dev
```

---

## Download and Build

The two repositories should be placed in the same catkin workspace. The workspace is named **`RELOC`**, and both repositories are cloned into its `src` directory.

### 1. Create the workspace and `src` directory

```bash
mkdir -p ~/RELOC/src
cd ~/RELOC/src
```

### 2. Clone DopRIOLoc

Replace the example URL below with the actual Git URL of your DopRIOLoc repository, then run the command:

```bash
git clone https://github.com/your-username/DopRIOLoc.git DopRIOLoc
```

### 3. Clone RaLiLoc2

```bash
git clone https://github.com/everaright/RaLiLoc2.git RaLiLoc2
```

### 4. Check the workspace directory structure

After cloning, the directory structure should look like this:

```text
~/RELOC/
└── src/
    ├── DopRIOLoc/
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   ├── config/
    │   ├── launch/
    │   └── ...
    └── RaLiLoc2/
        ├── package.xml
        ├── CMakeLists.txt
        └── ...
```

The exact internal directories may differ between repository versions. The important requirement is that both ROS packages are located under `~/RELOC/src/`.

You can check the downloaded directories with:

```bash
ls ~/RELOC/src
```

### 5. Return to the workspace root and compile

**Run `catkin_make` from `~/RELOC`, not from `~/RELOC/src`.**

```bash
cd ~/RELOC

source /opt/ros/noetic/setup.bash
catkin_make
```

### 6. Source the workspace

After the compilation succeeds, run:

```bash
source ~/RELOC/devel/setup.bash
```

To avoid sourcing the workspace manually every time you open a terminal, you can add the following lines to `~/.bashrc`:

```bash
source /opt/ros/noetic/setup.bash
source ~/RELOC/devel/setup.bash
```

Then reload the shell configuration:

```bash
source ~/.bashrc
```

> If either repository uses Git submodules, initialize them in that repository before compiling:
>
> ```bash
> cd ~/RELOC/src/DopRIOLoc
> git submodule update --init --recursive
>
> cd ~/RELOC/src/RaLiLoc2
> git submodule update --init --recursive
> ```

---

## Run

Make sure the workspace has been built and sourced in each terminal.

### 1. Normal mmWave-inertial odometry (SLAM)

Pure odometry, no prior map, no backend:

```bash
roslaunch doprio normal.launch
```

Overrides for a different rig:

```bash
roslaunch doprio normal.launch \
  dataset:=ntu \
  config_path:=$(rospack find doprio)/config/radar_livox_profile.yaml \
  radar_topic:=/radar_enhanced_pcl \
  imu_topic:=/livox/imu
```

### 2. Relocalization frontend

Run the frontend + prior-map publisher + RViz (the backend is started separately):

**Terminal 1 — DopRIOLoc frontend:**

```bash
source /opt/ros/noetic/setup.bash
source ~/RELOC/devel/setup.bash
roslaunch doprio reloc.launch
```

**Terminal 2 — RaLiLoc2 backend:**

```bash
source /opt/ros/noetic/setup.bash
source ~/RELOC/devel/setup.bash
roslaunch raliloc2 outdoor.launch
```

For an indoor prior map, use:

```bash
roslaunch raliloc2 indoor.launch
```

Finally, play your bag in another terminal after sourcing the ROS and workspace environments:

```bash
source /opt/ros/noetic/setup.bash
source ~/RELOC/devel/setup.bash
rosbag play <your_bag_file.bag>
```

---

## Prior map & initial matrix

Relocalization configuration lives in `config/reloc.yaml`:

```yaml
# Prior LiDAR map (.pcd), published on /Laser_map (backend) and /prior_map/chunk_* (RViz)
map_path: "/path/to/prior_map.pcd"

# Initial world -> map alignment (16 row-major numbers). Identity by default;
# set a non-identity matrix when the frontend world frame is not aligned with the map.
world_to_map_matrix: "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
```

`reloc.launch` loads this file into the `/reloc` namespace; the map publisher and the RaLiLoc2 backend read it at startup.

---

## Sensor profiles

Shipped profiles in `config/`:

- `radar_livox_profile.yaml` — default; enhanced 4D radar + Livox IMU.
- `ntu4dradar1.yaml`, `ntu4dradar2.yaml` — NTU 4DRadar dataset.

The frontend supports `dataset:=ntu` (`sensor_msgs/PointCloud`) and `dataset:=coloradar` (`sensor_msgs/PointCloud2`).

---

## Topics

| Direction | Topic | Type | Note |
|---|---|---|---|
| publish | `/doprio/odometry` | `nav_msgs/Odometry` | world → radar pose |
| publish | `/doprio/points` | `sensor_msgs/PointCloud2` | radar points in the body (`radar`) frame |
| publish | `/doprio/path` | `nav_msgs/Path` | front-end trajectory |
| publish (reloc) | `/Laser_map` | `sensor_msgs/PointCloud2` | full prior map, latched |
| publish (reloc) | `/prior_map/chunk_00` … `chunk_15` | `sensor_msgs/PointCloud2` | balanced spatial chunks for RViz |

---

## Backend

Localization against the prior map is performed by **RaLiLoc2**:

🔗 https://github.com/everaright/RaLiLoc2

---

## License

See `package.xml`.
