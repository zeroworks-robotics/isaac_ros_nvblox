# ESDF slice heights are absolute, so the 2D costmap breaks whenever the robot changes height

## Summary

`esdf_slice_min_height`, `esdf_slice_max_height` and `esdf_slice_height` are heights in
the **global frame**. They are read once at construction and never move. Any robot that
does not stay at a constant height in that frame therefore drifts out of its own slice:
the band that is supposed to sit just above the floor ends up somewhere else, and the
2D occupancy grid silently becomes wrong rather than empty or obviously broken.

Two ways this bites, from the same cause:

- **Driving down** (or a localizer that estimates a negative z): the slice floats above
  the robot. Low obstacles fall underneath it and are never reported. Past
  `esdf_slice_max_height` of descent the costmap is blank.
- **Driving up**: the slice sinks toward the ground. The floor enters the band and is
  reported as occupied, so the robot walls itself in.

This is already a known limitation — see
[Isaac ROS nvblox, how to use in slope environment?][forum], where NVIDIA's answer was
*"At the moment we only support flat environments in this context"* and, to the exact
request below, *"having the slice height relative to the base_link ... is a good idea,
but unfortunately something that we don't support right now."* This issue is that
request written up with a measurement and a patch.

[forum]: https://forums.developer.nvidia.com/t/isaac-ros-nvblox-how-to-use-in-slope-environment/333413

## Where

`nvblox_ros/src/lib/mapper_initialization.cpp` copies the configured heights into the
mapper once:

```cpp
initMapperParam("esdf_slice_min_height", ..., node);
initMapperParam("esdf_slice_height", ..., node);
```

and nothing writes them again. `NvbloxNode::processEsdf()` slices at whatever is there:

```cpp
if (params_.esdf_mode == EsdfMode::k2D) {
  sliceAndPublishEsdf("static", static_mapper_, ...);
}
```

The setters needed to do better already exist and are public —
`nvblox/integrators/esdf_integrator.h` lines 230, 243, 256:

```cpp
void esdf_slice_min_height(const float esdf_slice_min_height);
void esdf_slice_max_height(const float esdf_slice_max_height);
void esdf_slice_height(const float esdf_slice_height);
```

so this is a wiring gap, not a missing capability.

## Measurement

AgileX Ranger Mini V3, AGX Orin 32 GB, JetPack 6.2.1, `release-3.2`, a 3D LiDAR
localizer (6-DoF, so it estimates z) publishing `map -> odom`:

```
map -> base_link    z = -0.1621 m    roll -0.44 deg    pitch +0.81 deg
map -> odom         z = -0.1568 m
odom -> base_link   z = +0.0000 m     <- wheel odometry is exactly planar
```

The robot is on flat ground; the 16 cm is the localizer reconciling wheel odometry's
`z = 0` with the floor height of the prebuilt point-cloud map. With the slice configured
at `[0.05, 1.20]`, the band measured from the actual floor is

```
min  0.05 - (-0.1621) = 0.212 m
max  1.20 - (-0.1621) = 1.362 m
```

so a 15 cm test block placed 1 m in front of the robot never appears in
`static_occupancy_grid`, no matter how far `esdf_slice_min_height` is lowered — at
`0.05` it is already below the value at which the floor itself starts registering, and
the block is still 6 cm under the band.

Scaling that to a ramp, with the same `[0.05, 1.20]` configuration:

| robot z in global frame | effective band above the floor |
|---|---|
| 0 (the assumption) | 0.05 – 1.20 m |
| −0.16 (measured here) | 0.21 – 1.36 m — 15 cm obstacles invisible |
| −0.5 | 0.55 – 1.70 m — nothing below knee height |
| −1.2 | floor is above the band; costmap empty |
| +0.3 | floor inside the band; costmap solid |

## Why the documented workarounds do not cover this

Both suggestions in the forum thread are reasonable for the case there and neither helps
a robot whose height is the thing that moves:

- **`esdf_mode: 3d` and a 3D-capable planner.** `nvblox_node.cpp` line 801 gates the
  entire 2D output on `if (params_.esdf_mode == EsdfMode::k2D)`, so this drops
  `static_occupancy_grid` / `static_map_slice`. That is a planner rewrite, not a
  parameter change, and it is a large ask for consumers whose only problem is that the
  slice does not follow the robot.
- **Raise `esdf_slice_height`.** It selects the z at which the slice is *reported*, not
  the band that feeds it, and it is a constant like the others — so it moves with the
  global frame, not the robot.

## Suggested fix

Add an optional anchor frame. Empty by default, so existing behaviour is untouched:

```yaml
esdf_slice_anchor_frame_id: "base_link"      # "" = absolute heights, as today
esdf_slice_anchor_reset_tolerance_m: 0.02
```

When set, the three heights are read as offsets from that frame, and its z is added to
all three immediately before each ESDF update. The configured values must be cached at
construction, because after the first update the integrator holds anchored values and
re-reading them would accumulate the anchor height every tick.

Two subtleties are worth stating in the API rather than leaving to the caller.

**Stale blocks.** The ESDF update only revisits blocks whose TSDF changed, so blocks that
happen to be quiet keep distances computed against whatever bounds were in force when
they were last touched. Moving the slice invalidates all of them at once, and the result
looks like an ordinary costmap — there is no symptom until something drives into the
stale part. `UpdateFullLayer::kYes` handles it; the fix requests a full pass whenever the
anchor has moved further than the tolerance since the last one. On flat ground the anchor
is effectively constant and the full recompute never fires, so the cost is paid only
where it buys something.

**`updateEsdf()` and `updateEsdfSlice()` are not a general call and a variant of it.**
They are the 3D and 2D entry points, each latches `esdf_mode_`, and each CHECK-fails if
the other was used first:

```cpp
// mapper.cpp:523, in updateEsdfSlice()
CHECK(esdf_mode_ != EsdfMode::k3D) << "Currently, we limit computation of "
                                      "the ESDF to 2d *or* 3d. Not both.";
```

Reading the header, `updateEsdf(UpdateFullLayer)` looks like the general form and
`updateEsdfSlice()` like a specialisation of it, so calling the former to force a full
pass in a 2D configuration is the natural mistake — and it aborts the node on the next
tick, from inside `processEsdf()`, with a stack that points at `MultiMapper` rather than
at the caller. Renaming `updateEsdf()` to `updateEsdf3D()`, or having each one report the
conflict against the *configured* mode at call time, would make the constraint visible at
the point of use. `MultiMapper::updateEsdf()` already dispatches correctly, but hardcodes
`UpdateFullLayer::kNo`, so it cannot be used to request the full pass.

A patch against `release-3.2` is attached as
`0002-esdf-slice-anchor-frame.patch` (4 files, +110). It keeps the default behaviour
byte-identical when `esdf_slice_anchor_frame_id` is unset.

## Related

- [Isaac ROS nvblox, how to use in slope environment?][forum] — same request, answered
  "not supported right now", forwarded to engineering.
- `ISSUE-2-max-num-cameras-hardcoded-to-4.md` in this directory — unrelated, same rig.
