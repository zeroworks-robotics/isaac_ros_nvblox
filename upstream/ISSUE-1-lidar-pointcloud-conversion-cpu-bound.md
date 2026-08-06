# LiDAR pointcloud conversion is CPU-bound: 290 ms per cloud, collapses the whole nvblox tick

## Summary

`PointcloudConverter` copies every LiDAR point individually on the CPU before
uploading it to the GPU. On a 86,400-point cloud this costs **290 ms**, roughly
**50x the actual TSDF integration** for the same cloud, and it dominates the
entire nvblox tick. Enabling a LiDAR on an AGX Orin drops `ros/tick` from 98 Hz
to 0.5 Hz.

Uploading the message buffer verbatim in a single `cudaMemcpyAsync` and letting
the kernel do a strided read brings the same conversion to **0.98 ms** — a
**223x speedup** — with byte-identical reconstruction output.

The conversion kernel already receives `point_step`, but ignores it.

## Environment

| | |
|---|---|
| Platform | Jetson AGX Orin 32 GB devkit, JetPack 6.2.1 (L4T R36.4.4), CUDA 12.6 |
| ROS | ROS 2 Humble, `rmw_cyclonedds_cpp` |
| nvblox | `release-3.2`, `nvblox_ros` 3.2.5 |
| LiDAR | RoboSense AIRY, organized 900 (azimuth) x 96 (elevation) = 86,400 points, `PointXYZI`, `point_step` 16, 10 Hz |
| Cameras | 5x Orbbec Gemini 335Lg, 640x480 depth @ 30 Hz |

## Symptom

With the LiDAR enabled, everything stalls. `print_timings_to_console: true`
localises it immediately:

```
ros/lidar/conversion     mean 290.6 ms      <-- PointCloud2 -> depth image
ros/lidar/integration    mean   4.4 ms      <-- the actual TSDF work
```

Effect on the node's rates:

| | LiDAR off | LiDAR on |
|---|---|---|
| `ros/tick` | 98 Hz | **0.5 Hz** |
| `ros/update_esdf` | 9.5 Hz | **0.4 Hz** |

## Root cause

`nvblox_ros/src/lib/conversions/pointcloud_conversions.cu`,
`PointcloudConverter::depthImageFromPointcloudGPU` (line 150 on `release-3.2`)
repacks the cloud point by point into pinned host memory:

```cpp
// line 183
lidar_pointcloud_host_.clearNoDeallocate();
for (; iter_xyz != iter_xyz.end(); ++iter_xyz) {
  lidar_pointcloud_host_.push_back(
      Vector3f(iter_xyz[0], iter_xyz[1], iter_xyz[2]));
}
lidar_pointcloud_device_.copyFromAsync(lidar_pointcloud_host_, *cuda_stream_);
```

That is ~3.4 us per point over 86,400 points. It is only necessary because
`depthImageFromPointcloudKernel` (line 116) indexes its input as a **packed**
`Vector3f` array:

```cpp
__global__ void depthImageFromPointcloudKernel(
    const Vector3f* pointcloud,
    const Lidar lidar,
    const int num_bytes_between_points,   // <-- received, never used
    const int num_points,
    float* depth_image) {
  ...
  const Vector3f point = pointcloud[idx];   // <-- ignores the stride
```

The kernel is already handed `num_bytes_between_points`. Honouring it removes
the need for the CPU repack entirely.

Two smaller issues in the same function:

- The launch uses `lidar.numel()` for both the thread count and the `num_points`
  bound (lines 192, 196) rather than the cloud's real point count. For this
  sensor that launches 89,100 threads against an 86,400-point buffer.
- Buffers are sized from `lidar.numel()` (line 174) rather than the message.

## What it is not

Ruled out by measurement, in case this looks like something else:

- **Not GPU contention.** With all 5 cameras disabled, conversion still measured
  290 ms.
- **Not a range/filtering parameter.** Setting `lidar_max_valid_range_m` from 8.0
  to 2.0 left conversion at 293 ms while integration halved — the copy runs over
  every point *before* any range filtering, so no `lidar_*` parameter can help.
- **Not `checkLidarPointcloud`.** It sits outside the timer and is cached after
  the first cloud.

## Fix

Branch: [`cananella:fix/lidar-pointcloud-conversion-strided-read`](https://github.com/cananella/isaac_ros_nvblox/tree/fix/lidar-pointcloud-conversion-strided-read)
([diff against `release-3.2`](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox/compare/release-3.2...cananella:isaac_ros_nvblox:fix/lidar-pointcloud-conversion-strided-read))
— one commit, two files, +69/-25. It:

1. Uploads `pointcloud->data` verbatim in one `cudaMemcpyAsync`.
2. Changes the kernel's input to `const char*` and has it apply
   `num_bytes_between_points` — the value it was already being given.
3. Passes the message's real point count instead of `lidar.numel()`.
4. Falls back to the original CPU repack when the layout is not usable
   in place (x/y/z must be contiguous, 4-byte aligned, and inside one stride).

Result on the same hardware and sensor:

| | before | after |
|---|---|---|
| `ros/lidar/conversion` | 290.6 ms | **0.98 ms** |
| `ros/lidar` | 1.8 Hz (throttled to survive) | **10.1 Hz** (sensor native) |
| `ros/update_esdf` | 5.0 Hz | **9.5 Hz** |
| `ros/depth` | 79 Hz | **154 Hz** |
| `ros/tick` | 36 Hz | **99 Hz** |

Reconstruction is unchanged: occupancy 5.6% -> 5.9% and the map geometry matches
the pre-patch run, so the strided read is reading the same points.

## This also affects `main` (Isaac ROS 4.x), in a different place

On `main` the per-point CPU loop has moved, not gone —
`PointcloudConverter::copyPointsFromPointcloudMsgAsync`
(`pointcloud_conversions.cu` line 238):

```cpp
sensor_msgs::PointCloud2ConstIterator<float> iter_xyz(*pointcloud_msg, "x");
int idx = 0;
for (; iter_xyz != iter_xyz.end(); ++iter_xyz) {
  points_host_[idx][0] = iter_xyz[0];
  points_host_[idx][1] = iter_xyz[1];
  points_host_[idx][2] = iter_xyz[2];
  idx++;
}
```

Same root cause, same expected cost. Note that on `main`
`depthImageFromPointcloudKernel` is still defined (line 118) but has no
remaining call site, so the attached patch does not port across directly — the
equivalent fix belongs in `copyPointsFromPointcloudMsgAsync`.

**The linked branch is verified on `release-3.2` only.** We cannot test `main`
on this robot: `main` targets JetPack 7.x / Ubuntu 24.04 / CUDA 13, and this is
JetPack 6.2.1. The branch is offered as a working reference rather than a
ready-to-merge change — happy to open it as a PR against whichever branch you
would take, and to port it to `copyPointsFromPointcloudMsgAsync` for `main` if
that is the one you want.

## Why this may have gone unnoticed

A VLP-16 cloud is 28,800 points, so the same code costs ~100 ms — bad but
survivable. The AIRY's 86,400 points make it fatal.
