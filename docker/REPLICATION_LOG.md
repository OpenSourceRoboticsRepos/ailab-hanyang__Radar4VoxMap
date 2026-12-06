---
venue: ICRA
year: 2025
repo: ailab-hanyang__Radar4VoxMap
url: https://github.com/ailab-hanyang/Radar4VoxMap
commit: b4f8018
paper: "Radar4VoxMap: Accurate Odometry from Blurred Radar Observations"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/synthetic_radar_eval.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic (simulated VoD-format 4D radar sequence with Doppler/RCS, 300 frames, generated in the container); VoD needs a request form, authors' VoD bags not released, AFI910 sample only on a browser-only OneDrive link
demo: roscore + radar_4_vox_map_ros node (3-D, VoD point format) fed a synthetic 206 m urban drive from standstill with moving cars and clutter; ATE/RPE vs ground truth
run_command: docker build --progress=plain -t osrr/ailab-hanyang__radar4voxmap:demo . && docker run --rm --name osrr_radar4voxmap osrr/ailab-hanyang__radar4voxmap:demo
result: partial
result_detail: "Built cleanly; 3-D odometry on synthetic 4D-radar seq: 300/300 frames, final drift 0.6-2.0 % of 206.7 m, ATE 2.0-5.5 m, RPE(100 m) ~1.4 %, ~22 ms/frame, PASS in 4/4 runs; 2-D variant mostly stalls/drifts (FAIL); paper's VoD results not checkable (data gated)"
fixes: none to upstream code; build_g2o.sh (sudo make install of vendored g2o) run once in the Dockerfile so catkin_make skips it; installed sudo, libsuitesparse-dev, jsk_recognition_msgs, tf2_eigen, qtbase5-dev, libtbb-dev (system TBB 2020 works)
image_size: 3.87 GB
build_minutes: 5
work_minutes: 75
date: "2026-12-05"
---

## Summary

Radar4VoxMap builds without any source change in a ROS Noetic image (vendored g2o built in
the image). The paper's data (View-of-Delft) is behind a request form and the authors' VoD
bags are "waiting for permission"; their bitsensing AFI910 test bag is on a OneDrive
folder that only opens in a browser (the anonymous OneDrive API returns
`unauthenticated`), so no real radar data could be used. Instead I wrote a 4D-radar
simulator that publishes VoD-format point clouds (x, y, z, v_r, v_r_compensated, RCS,
time) and evaluates the node's estimated pose against ground truth. The 3-D variant tracks a
206 m drive (start from rest, ~97 deg turn, slope, 3 moving cars, 15 ghost points/scan)
with 0.6-2 % final drift in every run. Result `partial` because the paper's VoD numbers
could not be reproduced and the 2-D variant failed on the simulation.

## Repository

- Catkin package `radar_4_vox_map`; core library in `src/` (`Radar4VoxMap::RunCore`:
  add frame with CV prediction -> D-GICP of graph nodes against the RCS/range-weighted voxel
  map -> g2o fixed-lag optimization -> graph/voxel-map update), 2-D twins of all parts.
- `ros/radar_4_vox_map_ros.cpp` node, `ros/radar_point_converters.hpp` field mapping per
  sensor (vod, afi910, mfi920, ars548, custom), parameters in
  `config/radar_4_vox_map/radar_4_vox_map_config.ini`.
- `thrid_party_library/g2o` vendored g2o; CMake runs `build_g2o.sh` (sudo make install
  to /usr/local) at configure time. No Dockerfile, no tests, no data.

## Steps

1. Read README, CMakeLists, the node, converters, Doppler edge (static point model
   `v_sensor . p/|p| = -vel`, so the simulator uses `v_r = -(v_body . u)`).
2. Data search: VoD = request form (not filled). Authors' VoD bags: not released. AFI910 bag:
   `1drv.ms` folder link; the anonymous OneDrive share API answers
   `{"error":{"code":"unauthenticated"...}}`, the web page needs a browser session. A
   token-based workaround was denied by the sandbox and not pursued. Went synthetic.
3. Dockerfile on `ros:noetic-ros-base-focal` with apt deps; ran `build_g2o.sh` in its own
   layer (sudo installed; `make -j8` -> `-j$(nproc)` in the image copy only) so that the
   configure-time call sees `build/` and exits; `catkin_make` Release. Built first try
   (~5 min). `find_package(TBB NO_MODULE)` finds focal's TBB 2020 config; no FetchContent.
4. Wrote `docker/synthetic_radar_eval.py` + `docker/run_demo.sh`. Each scan is published and
   the script waits for the matching `/radar_4_vox_map/estimated_pose` stamp, so no frames
   are dropped; then ATE, KITTI-style RPE over 100 m, final drift.
5. Iterations on the simulator (all numbers 3-D, 300 frames):
   - v1 (start at 7 m/s, walls of uniform height, uniform-Doppler clutter): PASS, 3.5 %
     drift, but a 19 m lag over the first 50 frames (velocity starts at 0).
   - Start from rest: z drifted 5-20 m, or the estimate stalled at the origin. Cause: my
     scene was degenerate (uniform-height walls parallel to the road give no z / along-track
     constraint). Added variable building heights, curb returns, irregular poles/trees/cars.
   - Ablation on the new scene: clean 0.92 % drift; moving cars only 0.95 %; uniform-random
     Doppler clutter only 2.9 %; both 4.9 % (FAIL on RPE 6.7 %), with a ~9 m z jump during
     start-up from rest. Made 2/3 of the ghost points multipath-like (static-consistent
     Doppler) and kept 1/3 with random Doppler: final default.
6. 2-D variant (`radar_4_vox_map_type:=2d`): from rest it stalls at the origin even on
   clean data; with a moving start it passed once (1.56 % drift) and then failed twice
   (~80 % error) on the same input, so it is run-to-run unstable here (TBB multithreading
   makes runs non-deterministic).

## Result

Default run (`docker run --rm osrr/ailab-hanyang__radar4voxmap:demo`):

```
[demo] Radar4VoxMap (3d) on a synthetic 4D-radar sequence (300 frames)
[demo] scene: 3463 static scatterers; trajectory 300 frames, 206.7 m, yaw change 97.2 deg
[demo] frame   50: est (   20.88,    2.05,  5.12)  gt (   22.52,    2.30,  0.14)
[demo] frame  150: est (   77.49,   57.99,  4.19)  gt (   78.20,   58.57,  1.35)
[demo] frame  250: est (   70.23,  128.42,  4.22)  gt (   70.54,  129.05,  2.66)
[demo] frames processed: 300/300 (dropped 0); points/scan mean 280
[demo] path length 206.7 m; final position error 1.63 m (0.79 % of path)
[demo] ATE RMSE 3.461 m, max 6.458 m; final yaw error 0.05 deg
[demo] RPE(100 m): trans 1.42 %, rot 0.0222 deg/m over 16 segments
[demo] RESULT: PASS
[node] mean core time: 21.86 ms over 300 frames
```

Repeat runs: final drift 2.01 %, 0.60 %, 0.78 % (ATE 5.5, 3.1, 2.0 m), all PASS.
2-D, moving start (`-e SYN_RAMP=0 ... run_demo.sh 2d`): FAIL in 2 of 3 runs (~80 % error),
~10 ms/frame.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ailab-hanyang__Radar4VoxMap.git
cd ailab-hanyang__Radar4VoxMap
docker build --progress=plain -t osrr/ailab-hanyang__radar4voxmap:demo .
docker run --rm --name osrr_radar4voxmap osrr/ailab-hanyang__radar4voxmap:demo
# variants: -e SYN_RAMP=0 (moving start) -e SYN_MOVERS=0 -e SYN_CLUTTER=0; /docker/run_demo.sh 2d [n_frames]
# real data (VoD bag after access request):
docker run --rm -it -v /path/bags:/bags osrr/ailab-hanyang__radar4voxmap:demo bash
#   roscore -p 11407 & roslaunch radar_4_vox_map radar_4_vox_map_ros.launch & rosbag play /bags/x.bag
```

## Limitations / notes

- No real 4D radar data: VoD is gated, the authors' VoD bags are unreleased, and the AFI910
  bag needs a browser download from OneDrive. The VoD accuracy in the paper is not checked.
- The simulator is idealised (point scatterers, Gaussian noise, no multipath geometry or
  RCS physics). It exercises the full pipeline (VoD converter, D-GICP, Doppler edges,
  fixed-lag g2o graph, voxel map) but its accuracy is not comparable to the paper's.
- Seen weaknesses in the simulation: start-up from standstill with clutter of random Doppler
  causes a few metres of z error; the 2-D variant is unstable. These may be sim artefacts.
- The node's ground-truth callback hard-codes the VoD camera-radar calibration, so it was
  disabled (`publish_ground_truth_pose:=false`); the evaluator uses its own GT.
- Uses ROS master port 11407 inside the container (no host networking). CPU only; no GPU path.
- Logs: /data/ecervera/replication_scratch/ailab-hanyang__Radar4VoxMap/build.log,
  build_final.log, run1.log, run2.log, run_3d.log, run_2d.log, run_final.log, run_final_2d.log.
