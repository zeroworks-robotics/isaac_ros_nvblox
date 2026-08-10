# Upstream report drafts — NVIDIA-ISAAC-ROS/isaac_ros_nvblox

Drafts only. **Nothing has been submitted upstream.**

| File | What it is |
|---|---|
| `ISSUE-1-lidar-pointcloud-conversion-cpu-bound.md` | Perf bug: per-point CPU copy in `PointcloudConverter`, 290 ms -> 0.98 ms. The substantive one. |
| `ISSUE-2-max-num-cameras-hardcoded-to-4.md` | Enhancement: `kMaxNumCameras = 4` blocks 5-camera rigs. |
| `ISSUE-3-esdf-slice-heights-are-not-robot-relative.md` | Enhancement: the 2D slice sits at a fixed height in the global frame, so the costmap breaks on ramps and under any localizer that estimates z. NVIDIA has already answered this one "not supported right now" on the forum. |
| `0001-lidar-pointcloud-conversion-strided-read.patch` | The fix for issue 1, verified on the robot. Same content as the branch below. |
| `0002-esdf-slice-anchor-frame.patch` | The fix for issue 3. Adds an optional `esdf_slice_anchor_frame_id`; empty (the default) keeps current behaviour. |

The fix is also pushed as a branch, which is what issue 1 links to:

- `cananella:fix/lidar-pointcloud-conversion-strided-read` — commit `d278dc7`,
  based on upstream `release-3.2` (`7908a18`), 2 files, +69/-25.
- [diff against release-3.2](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox/compare/release-3.2...cananella:isaac_ros_nvblox:fix/lidar-pointcloud-conversion-strided-read)

Code there is byte-identical to what was verified on the robot; only comments
were reworded to read as upstream code rather than as a downstream patch.

Both issues are new — a search of the upstream tracker found no existing report
of either. Related but distinct: [#107](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox/issues/107)
(LiDAR intrinsics check failure, open, no response).

## Status of the patch

`0001-...patch` applies to `release-3.2` and is **verified on hardware**
(AGX Orin 32 GB, JetPack 6.2.1, RoboSense AIRY): 223x faster conversion,
reconstruction unchanged.

It does **not** apply to `main`. On `main` the LiDAR path moved to
`copyPointsFromPointcloudMsgAsync` and `depthImageFromPointcloudKernel` is dead
code with no call site. The same root cause is present there, but the fix has to
be rewritten — and cannot be tested here, since `main` targets JetPack 7.x /
Ubuntu 24.04 / CUDA 13 while this robot is JetPack 6.2.1. Issue 1 says this
explicitly rather than implying the patch is portable.

## If these become PRs

`CONTRIBUTING.md` requires a DCO sign-off on every commit:

```bash
git commit -s -m "..."      # Signed-off-by: mg.Jung <mg.jung@zeroworks.co.kr>
```

Contributions are Apache 2.0. The upstream default branch is `main`; a PR
against `release-3.2` is unlikely to be merged, since release branches are
release snapshots.

## Source of the measurements

Everything quoted comes from the deployment on the robot — see
`~/nvblox_cona/README.md` at `cona@192.168.50.219`, and the patched build in
`~/nvblox_ws/`. Numbers were produced with `print_timings_to_console: true` and
`print_rates_to_console: true`.
