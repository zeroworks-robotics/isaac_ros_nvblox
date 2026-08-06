# nvblox_cona

nvblox local-costmap bringup for the CoNA robot (AgileX Ranger Mini V3):
5x Orbbec Gemini 335Lg GMSL depth cameras + a RoboSense AIRY LiDAR, producing a
2D ESDF slice for local planning.

This branch (`zeroworks-main`) carries both source patches this config depends
on, so cloning and building this repo is enough — no separate patch step.

## Requirements

Jetson AGX Orin, JetPack 6.2.1 (Ubuntu 22.04, CUDA 12.6), ROS 2 Humble.
Isaac ROS 4.x targets JetPack 7.x, which is why this sits on `release-3.2`.

## Build

The Isaac ROS dependencies come from apt. Add the repo once:

```bash
curl -sSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
  | sudo gpg --dearmor -o /usr/share/keyrings/isaac-ros.gpg
echo "deb [signed-by=/usr/share/keyrings/isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-3 jammy release-3.0" \
  | sudo tee /etc/apt/sources.list.d/isaac-ros.list
sudo apt-get update && sudo apt-get install -y ros-humble-isaac-ros-nvblox
```

That pulls ~48 packages and removes nothing. Then build this repo as an overlay:

```bash
mkdir -p ~/nvblox_ws/src && cd ~/nvblox_ws/src
git clone -b zeroworks-main --recurse-submodules \
  https://github.com/zeroworks-robotics/isaac_ros_nvblox.git

source /opt/ros/humble/setup.bash
export PATH=/usr/local/cuda/bin:$PATH        # nvcc is NOT on PATH by default
cd ~/nvblox_ws
colcon build --symlink-install \
  --allow-overriding nvblox_msgs nvblox_nav2 nvblox_ros nvblox_ros_common \
                     nvblox_ros_python_utils nvblox_rviz_plugin \
  --packages-up-to nvblox_cona \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
               -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
```

Two things bite here:

- **`nvcc` is not on `PATH`** on the stock image; without it CMake fails with
  "No CMAKE_CUDA_COMPILER could be found".
- **`--allow-overriding`** is required because the apt packages provide the same
  package names. Source the overlay *last* so it shadows them.

## Run

```bash
source /opt/ros/humble/setup.bash
source /etc/coga-robotics/cona/setup.bash    # ROS_DOMAIN_ID=217, cyclonedds
source ~/nvblox_ws/install/setup.bash

ros2 launch nvblox_cona nvblox_cona.launch.py
```

| argument | default | |
|---|---|---|
| `use_lidar` | `True` | integrate the AIRY |
| `use_color` | `False` | colorized 3D mesh; not needed for the costmap |
| `config` | `config/nvblox_cona_lidar.yaml` | parameter file |
| `lidar_topic` | `/rslidar_points` | |

## Outputs

| Topic | Type | Use |
|---|---|---|
| `/nvblox_node/static_occupancy_grid` | `nav_msgs/OccupancyGrid` | straight into the CoNA planner (same type as `/planning_map`) |
| `/nvblox_node/static_map_slice` | `nvblox_msgs/DistanceMapSlice` | Nav2 layer (`nvblox::NvbloxCostmapLayer`) |
| `/nvblox_node/static_esdf_pointcloud` | `sensor_msgs/PointCloud2` | debug |
| `/nvblox_node/mesh` | `nvblox_msgs/Mesh` | debug |

## Configuration notes

**`global_frame: odom`, not `map`.** `map → odom` is republished by AMCL at
10 Hz and jumps on relocalization, which smears the TSDF. `odom → base_link` is
continuous at 50 Hz, and `map_clearing_radius_m: 8.0` bounds the map so
odometry drift never accumulates.

**Slice band 0.15–1.20 m.** Any voxel in that band marks its 2D cell as an
obstacle; `base_link` sits at z = 0 in `odom`, so these are heights above the
ground. Floor showing up as occupied → raise `esdf_slice_min_height`. Low
obstacles missed → lower it and consider `voxel_size: 0.04`.

**The LiDAR cannot see low obstacles.** The AIRY is mounted dome-up at
`base_link + 0.80 m`; its beams span elevation +0.30° … +88.10°, and 85% of
returns land on the ceiling at 2.5–2.75 m. It widens the map and clears unknown
space (unknown within 1 m of the robot: 43% → 4%); it does not add obstacles
below 0.80 m. The cameras do that.

**Camera slots.** `camera_0..camera_4` map to front / front-down / left / right
/ rear in `nvblox_cona.launch.py`. Slot order is arbitrary but must stay stable.

## What this branch patches in `nvblox_ros`

| | |
|---|---|
| `kMaxNumCameras` 4 → 5 | stock nvblox_ros aborts above four cameras |
| `pointcloud_conversions` strided read | LiDAR conversion 290 ms → 0.98 ms; without it the LiDAR collapses `ros/tick` from 98 Hz to 0.5 Hz |

Neither is fixed upstream. Reapply on any nvblox upgrade. The conversion fix is
written up for NVIDIA in `upstream/` at the repo root.
