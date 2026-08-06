# `kMaxNumCameras` is hardcoded to 4, blocking 5+ camera rigs

## Summary

`nvblox_ros` caps the number of depth cameras at 4 through a compile-time
constant. Rigs with more cameras need a source patch. Raising the constant and
adding the matching topic slots was sufficient to run 5 cameras with no other
change, which suggests the limit is arbitrary rather than structural.

## Where

`nvblox_ros/include/nvblox_ros/nvblox_node.hpp` — line 296 on `release-3.2`,
line 294 on `main` (unchanged):

```cpp
/// Number of cameras supported (number of subscribers created).
static constexpr size_t kMaxNumCameras = 4;
```

It sizes three parallel `std::array`s of topic base names
(`kDepthTopicBaseNames`, `kColorTopicBaseNames`, `kSegTopicBaseNames`), and is
enforced in `nvblox_node.cpp` line 79:

```cpp
CHECK_LE(params_.num_cameras, kMaxNumCameras);
```

so exceeding it is a hard abort, not a warning.

## Use case

An AgileX Ranger Mini V3 with five Orbbec Gemini 335Lg GMSL cameras
(front, front-down, left, right, rear), used to build a local costmap for
navigation. Dropping to four leaves a blind sector; which sector depends on
which camera you sacrifice, and none of the five is redundant:

| slot | mounting |
|---|---|
| front | level, forward |
| front-down | 55 deg down, near-field ground |
| left | yaw +72 deg, 20 deg down |
| right | yaw -72 deg, 20 deg down |
| rear | yaw 180 deg, 55 deg down |

## What we changed

Raised the constant to 5 and appended `camera_4/depth`, `camera_4/color` and
`camera_4/mask` to the three arrays. Nothing else. All five cameras integrate
correctly and the node is stable at 640x480 depth x 5 @ 30 Hz on an AGX Orin
32 GB (`ros/depth` ~150 Hz aggregate).

## Request

Either raise the constant to something less likely to be hit, or make the
subscriber set sized at runtime from the existing `num_cameras` parameter and
generate the topic names rather than storing them in fixed arrays. The latter
removes the constant entirely.

If a runtime-sized version would be accepted we're glad to prepare it — worth
agreeing on the approach first, since it changes more than a constant.

## Environment

Jetson AGX Orin 32 GB, JetPack 6.2.1, CUDA 12.6, ROS 2 Humble,
`nvblox_ros` 3.2.5 (`release-3.2`).
