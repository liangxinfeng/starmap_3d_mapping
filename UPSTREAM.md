# Upstream provenance

FAST-LIO2 ROS2: https://github.com/hku-mars/FAST_LIO/tree/ROS2
Pinned commit: a4743b095409588842a5b30ddfa27e29d2f99164.
ikd-Tree pinned submodule: e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4.
Original LICENSE and source notices retained. New integration distributed under GPL-2.0.

AIRY format reference: https://github.com/RuanJY/robosense_fast_lio (AIRY absolute timestamp semantics).
Factory calibration protocol: https://robosense-robotics.github.io/product-manual/en/Airy/#c17-imu-calibration-data
Factory quaternion describes IMU in LiDAR. FAST-LIO needs the inverse transform.
Calibration was read from robot 345's DIFOP packets (1092:1120), not copied from a different sensor.

Changes to core: AIRY-only timestamp preprocessor; remove Livox driver dependency;
private topics/TF names; 2-second IMU initialization and gravity alignment;
bounded buffers/path/export voxels; sensor QoS; unique atomic PCD export;
preserve ROS shutdown handling; no raw scan accumulation or source-tree debug logs.

No code from the untested L-Anjing fork is installed.

Historical v0.2 ROS2 global mapping extension (2026-10-19): module decomposition informed by
https://github.com/zhanjiawang/combination_slam . New `airy_slam_*` implementation
uses a polar maximum-height place descriptor, trimmed ICP, and SciPy sparse
robust SE(3) least squares. It does not copy that repository's ROS1 backend,
does not use GTSAM/iSAM2, and does not include its octree NDT or plane localizer.
Frontend AIRY adaptation remains the above pinned FAST-LIO2 code.

v0.3 native localization (2026-10-20): `src/localization/` ports the
`context_localization` and `plane_localization` algorithm cores from the local
combination_slam-main source. Original file SHA256 values are recorded in
`src/localization/UPSTREAM_SHA256.json`; original attribution notices are retained.
ROS1 callbacks, binary map deserialization and ROS1 visualization were not copied.
The source snapshot does not contain a top-level license grant for the plane/octree
code; its ownership is not relabeled as our GPL code. The v0.3 integration was
initially made locally. Original notices and provenance are retained here;
the package-level GPL declaration does not grant or replace third-party rights.

Retained algorithms: Scan Context height/ring/sector descriptor and yaw search;
distribution octree statistics; plane-octree local extraction and hierarchical
fusion; plane selection; plane triplet correspondences, coplanarity scoring and
occupancy verification; octree-distribution NDT objective and SE(3) Jacobian.
The adapter builds indexes from checked AIRY keyframes and optimized poses.
Query descriptors do not append to the map index. The libraries have separate
handles and hidden C++ symbols to avoid colliding upstream octree types.

AIRY adaptations: 0.75m extraction cells for already-downsampled keyframes,
0.5m distribution cells, minimum 7 returns per leaf; 0.18m fusion distance.
Gravity-levelled clouds use upward horizontal normals. Triplet rotations use SVD
instead of the singular parallel-normal construction; translations use QR.
Candidate clustering uses rotation angle/translation instead of averaging Euler
angles; original plane-score wrong-index and one-candidate verification bugs are
avoided. Rank/finite checks and bounded NDT steps replace an unchecked inverse.
Plane search is capped at 4096 clusters/3 seconds, 48 occupancy checks and 8 NDT
verifications per query. Both engines require geometry verification and two
consistent frames, including manual seeds. Neither silently falls back to ICP.
The v0.2 mapping loop-closure/graph optimizer remains unchanged.

Context global retrieval evaluates all 60 sector rotations with the original
Scan Context cosine metric. The upstream sector-key shortcut's narrow search
window missed the correct heading in a captured AIRY view despite a strong
geometric match. Full heading search fixes this without weakening occupancy,
NDT, ambiguity or two-frame confirmation gates. The original 80m descriptor
radius is retained. Five captured live frames pass acquisition then tracking.
The native library resolver supports both regular and colcon symlink installs.
