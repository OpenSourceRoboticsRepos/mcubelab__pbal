# CLAUDE.md

## What this is

`pbal` implements the "contact configuration regulation" estimator and controller of
Taylor, Doshi and Rodriguez (RA-L/ICRA 2022 "Manipulation of unknown objects via contact
configuration regulation", and IROS 2023 "Object Manipulation Through Contact Configuration
Regulation: Multiple and Intermittent Contacts"). A Franka Panda pushes polygonal objects
against the ground and walls; a factor-graph estimator (GTSAM) fuses force/torque,
proprioception and a cheap vision heuristic to infer the contact configuration, and a
QP/barrier-function controller regulates it.

It is a ROS 1 (catkin) package (`package.xml`, `CMakeLists.txt`, `msg/`, `launch/`), but all
logic is in Python under `src/`, and most nodes can replay a recorded experiment without ROS.

## Layout (src/)

- `Helpers/ros_manager.py` - all ROS plumbing. `ros_manager(load_mode=True, path, fname)`
  replays a recorded `.pickle` (+ `_near_cam_color_image_raw.avi`) instead of subscribing.
- `Estimation/` - estimators: `gtsam_advanced_estimator.py` (IROS 2023 factor graph),
  `gtsam_pivot_estimator_production.py`, `wrench_cone_estimation.py`,
  `sliding_estimation_wrench_cone.py`, `image_segmentation.py` (fast polygon vision),
  `tests/test_gtsam_advanced_estimator.py` (`gtsam_operator`, `get_shape_prior`).
- `Modelling/` - `convex_hull_estimator.py`, `modular_barrier_controller.py` (QP controller),
  `system_params.py`, `ablation_analysis01.py` (paper's Table I ablation), `shape_description/`.
- `ControlandExecution/` - controller nodes (need the robot).
- `HAL/` - hardware interface (Franka, RealSense, AprilTags).
- `PlottingandVisualization/` - live overlays and QP debug plots.
- `Deprecated/` - old code.

## Dependencies

Python 3, numpy < 2 (pickles reference `numpy.core.numeric`), scipy, matplotlib, cvxopt,
OpenCV, GTSAM >= 4.2 Python bindings (`CustomFactor`), `rospy` (imported at module level
by some nodes even in load mode).

## Data

The authors' recordings are on Dropbox (link in README.md, 7 GB in total). The IROS 2023
ablation uses `IROS_ablation_data/test_data-experiment000{2,3,4}` (~101 MB).
`docker/fetch_data.sh` downloads just those files.

## Docker (replication)

- `Dockerfile` (root): `ros:noetic-ros-core-focal` + pip numpy 1.24.4, gtsam 4.2, cvxopt,
  opencv-python-headless; fetches the ablation data at build time; non-root user `pbal`.
- `docker/run_demo.sh` (default CMD): runs the three ablation trials through
  `docker/run_ablation.py` (which calls `Modelling/ablation_analysis01.py` functions with the
  parameters from its `__main__`, data path from `PBAL_DATA`), prints a table of RMSE [cm]
  vs. the paper's Table I and `[demo] RESULT: PASS|FAIL`. The vision shape prior
  (`image_segmentation.fast_polygon_estimate`) samples with Python `random`; `PBAL_SEED`
  (default 0, `none` = unseeded) makes runs deterministic. K+V / K-only RMSE vary noticeably
  with the seed (e.g. wall pivot 1.35-5.5 cm).

```
docker build -t osrr/mcubelab__pbal:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mcubelab__pbal:demo
```

CPU only; no GPU code in the repository. The controllers and live nodes need the real robot.
