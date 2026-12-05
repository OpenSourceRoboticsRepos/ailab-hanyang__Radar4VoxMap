# CLAUDE.md

## What this is
Radar4VoxMap (ICRA 2025, Hanyang Univ.): 4D imaging-radar-only odometry. A per-scan
Doppler-GICP registration against an RCS/range-weighted voxel distribution map, inside a
g2o fixed-lag smoothing graph (PV states: pose + velocity, constant-velocity binary edges,
Doppler unary edges, optional virtual gravity alignment). 3-D (default) and 2-D variants.
Evaluated on View-of-Delft (VoD, access by request form); a bitsensing AFI910 test bag is on
OneDrive (browser-only link).

## Build (native)
ROS 1 Noetic catkin package `radar_4_vox_map`. Deps: PCL, Eigen3, Qt5, OpenMP, TBB,
SuiteSparse, jsk_recognition_msgs, tf2_eigen. `CMakeLists.txt` runs
`thrid_party_library/g2o/build_g2o.sh` at configure time, which builds the vendored g2o and
`sudo make install`s it into /usr/local (skipped if `thrid_party_library/g2o/build/` exists).
`catkin_make` in a workspace containing the repo.

## Run
`roslaunch radar_4_vox_map radar_4_vox_map_ros.launch` (VoD, topic `/radar/points`,
`radar_dataset_type:=vod|afi910|mfi920|ars548|custom`, `radar_4_vox_map_type:=3d|2d`),
then play a bag. `radar_4_vox_map_afi910.launch` for the AFI910 sample.
Outputs: `/radar_4_vox_map/estimated_pose` (PoseStamped, radar frame relative to first scan),
`estimated_pose_array`, `twist`, voxel map / graph markers, `/tf`.
Parameters: `config/radar_4_vox_map/radar_4_vox_map_config.ini`.

## Architecture
- `src/radar_4_vox_map.cpp` – `RunCore`: AddNewFrame -> RunIcpAll -> RunOptimization ->
  UpdateGraph -> UpdateVoxelMap -> GetLastVertexInfo (and 2-D twin).
- `src/graph_optimizer/` – g2o graph, vertices (PV 3-D, PV2 2-D), edges (DICP, Doppler,
  CV prediction, gravity align).
- `src/voxeled_rcs_mapper/` – voxel distribution map, (D-)GICP registration.
- `ros/radar_4_vox_map_ros.cpp` – ROS node; `ros/radar_point_converters.hpp` – per-sensor
  PointCloud2 field mapping (VoD: x,y,z,RCS,v_r).
- `thrid_party_library/` – vendored g2o, TBB fetch fallback.

## Docker (replication)
- `Dockerfile` (ros:noetic-ros-base-focal): apt deps, prebuilds g2o via `build_g2o.sh`,
  `catkin_make` Release.
- `docker/run_demo.sh [3d|2d] [n_frames]` – roscore (port from ROS_MASTER_URI, 11407),
  node with `radar_dataset_type:=vod`, then `docker/synthetic_radar_eval.py`.
- `docker/synthetic_radar_eval.py` – simulates a VoD-format 4D radar (Doppler, RCS, noise,
  moving objects, clutter) along a curved hilly 10 Hz trajectory in a synthetic street,
  publishes scans synchronously and reports ATE / RPE(100 m) / final drift, prints
  `[demo] RESULT: PASS|FAIL` (PASS: no dropped frames, final drift and RPE < 5 %).
  Env knobs: SYN_RAMP (accelerate-from-rest seconds, 0 = moving start), SYN_MOVERS, SYN_CLUTTER.
  3-D passes consistently (0.6-2 % final drift); the 2-D variant mostly fails on this sim.
```
docker build --progress=plain -t osrr/ailab-hanyang__radar4voxmap:demo .
docker run --rm --name osrr_radar4voxmap osrr/ailab-hanyang__radar4voxmap:demo
```
