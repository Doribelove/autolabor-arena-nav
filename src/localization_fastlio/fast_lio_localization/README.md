# FAST-LIO known-map localization

This ROS Noetic package integrates the architecture of
[HViktorTsoi/FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)
into the NVIDIA + J6M runtime. The upstream package combines high-frequency
FAST-LIO odometry with low-frequency, coarse-to-fine scan-to-map ICP and a
`map -> camera_init` correction.

Reference revision inspected for this adaptation:
`2bc274ed0b36d14a5c34ada5e1473d52aa1db0d2` (`main`).

The upstream implementation targets Python 2 and Open3D 0.7/0.9. This package
is a C++14/PCL adaptation for ROS Noetic and ARM64; it does not copy the old
Python runtime. It retains the upstream GPL-2.0 licensing designation and
publishes project-specific health state for the navigation velocity gate.

## Runtime graph

```text
FAST-LIO: camera_init -> body (high-rate odometry)
                          |
current /cloud_registered + prior PCD + /initialpose
                          |
local fine ICP -> quality gate -> optional coarse/fine fallback -> map -> camera_init
                          |
                    map -> body /localization
```

The point cloud published by FAST-LIO is already expressed in `camera_init`.
ICP therefore estimates `map_T_camera_init` directly. An RViz 2-D initial pose
is interpreted as the base pose; the configured MID360/base offset and current
FAST-LIO odometry are used to derive the initial map-to-odometry transform.
The localizer first refines that operator seed with a tight correspondence
radius.  It only enters the broad coarse-to-fine search when local refinement
does not satisfy the existing inlier, overlap, and RMSE gates.  This prevents a
good nearby seed from being pulled into a similar aisle several metres away
while retaining rough-pose recovery for genuinely distant seeds.

Velocity is permitted only while `/fast_lio/localization_status` starts with
`state=LOCALIZED;`. Failed ICP, stale scan/odometry, or an expired successful
match changes the state, closes the gate, and cancels the active move_base goal.
An initial pose is accepted only while both scan and odometry receipts are
fresh, and two consecutive quality-approved ICP matches are required before
the state becomes `LOCALIZED`.

The manual `/initialpose` interface retains its rough 2-D base-pose semantics.
The combined Qt launcher also provides a **button-triggered** global initializer:
`scripts/automatic_initial_pose.py` waits for `/fast_lio/auto_initialize` (Trigger),
then runs geometric correlation and multi-candidate 3-D registration once.
It does not search on startup or retry a failed request automatically. Ambiguous
or weak matches do not publish a new seed; manual initialization during a search
takes precedence. The initializer sends a full map-to-camera_init transform on
`/fast_lio/automatic_initial_transform`; this C++ localizer remains the sole TF
publisher and applies its existing continuous registration checks.

See the workspace `docs/AUTOMATIC_INITIAL_POSE.md` for the Qt button, algorithm,
limitations and isolated validation. This is finite-candidate geometric search,
not descriptor-based kidnapped-robot recovery with a global-optimality guarantee.
