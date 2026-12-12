---
venue: ICRA
year: 2019
repo: tudelft-iv__multi_sensor_calibration
url: https://github.com/tudelft-iv/multi_sensor_calibration
commit: 232f5c4
paper: An Extrinsic Calibration Tool for Radar, Camera and Lidar
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_main.py, docker/check_rmse.py, docker/check_board.py
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: bundled
demo: lidar and mono board detectors on bundled pcd/images, optimizer (FCPE/MCPE/PSE, README examples) on bundled CSVs, and the full ROS accumulator+optimizer pipeline on example_data.yaml; RMSEs checked against the README
run_command: docker build -t osrr/tudelft-iv__multi_sensor_calibration:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v $PWD/out:/out osrr/tudelft-iv__multi_sensor_calibration:demo
result: success
result_detail: "all 5 README optimizer examples reproduce every RMSE to 5 decimals (e.g. FCPE camera-lidar 0.01525, lidar-radar 0.01427, camera-radar 0.02111); detectors find the 0.24 m board square in the bundled pcd and both images; ROS pipeline matches README (0.01459/0.02386/0.02212) only after zeroing radar z in example_data.yaml (as shipped radar RMSE 1.58 m); demo 2.5 min, RESULT: PASS"
fixes: refreshed expired ROS apt key; dropped PIP_NO_CACHE_DIR env (crashes bionic pip 9); pinned rmsd 1.4, tikzplotlib 0.9.8, rospkg 1.4.0, catkin_pkg 0.4.24 for Python 3.6 rospy; Agg backend with plt.show saving figures; PYTHONUNBUFFERED for server.py log; example_data.yaml radar z (RCS) set to 0 in a copy for the ROS example
image_size: 2.53 GB
build_minutes: 3
work_minutes: 50
date: "2026-12-12"
---

## Summary

The TU Delft IV extrinsic calibration toolbox (lidar / camera / radar, ROS 1) builds cleanly in a
ROS Melodic container (the distribution the README names as tested). The headless demo runs the
lidar detector on the bundled point cloud, the monocular detector on the two bundled images, the
Python optimizer on every README example (FCPE, outlier example with and without ignore file,
4-sensor MCPE, plus MCPE and PSE on the clean data), and the full ROS pipeline (roscore +
accumulator + optimizer service). All README RMSE values are reproduced to the printed precision.
The one discrepancy: the ROS example YAML (`accumulator/data/example_data.yaml`) stores the radar
RCS in `z`, which the current `server.py` interprets as a 3D radar position; loaded as shipped the
radar RMSE is 1.58 m instead of 0.0146 m. With radar `z` set to 0 in a copy (what the current
`radar_detector` publishes for a 2D radar), the README numbers are reproduced (0.01459 / 0.02386 / 0.02212).

## Repository

- Code: https://github.com/tudelft-iv/multi_sensor_calibration (confirmed from `git remote -v`), HEAD 232f5c4 (May 2021).
- Paper: the venue index had no title. The README states "For more information, we would like to
  refer to the ICRA 2019 conference paper" and asks to cite "[1] Joris Domhof, Julian F. P. Kooij and
  Dariu M. Gavrila, An Extrinsic Calibration Tool for Lidar, Camera and Radar, ICRA 2019". The
  published title (TU Delft repository record) is "An Extrinsic Calibration Tool for Radar, Camera
  and Lidar", ICRA 2019, pp. 8107-8113, DOI 10.1109/ICRA.2019.8794186. The code at HEAD also contains
  the extensions of the follow-up journal paper (Domhof et al., "A Joint Extrinsic Calibration Tool for
  Radar, Camera and Lidar", IEEE T-IV 2021): PSE/MCPE/FCPE configurations.
- Catkin packages: common, lidar_detector, mono_detector, stereo_detector, radar_detector
  (astuff `radar_msgs`), accumulator, optimization (Python 3), urdf_calibration, launch files.
- No Dockerfile upstream; no neural networks.

## Steps

1. Read README, CMakeLists, package.xml, the CLIs and `optimization/src/{main,server}.py`.
2. Dockerfile on `ros:melodic-perception-bionic`: removed the old ROS apt source and installed the
   current ROS key (the key in old images expired), installed pcl_ros, cv_bridge, image_geometry,
   camera_calibration_parsers, ros_numpy, astuff_sensor_msgs, kdl_parser, urdf, python3
   numpy/scipy/sklearn/matplotlib/yaml.
3. First build failed at pip: `TypeError: expected str, bytes or os.PathLike object, not int` (bionic
   pip 9 cannot parse `PIP_NO_CACHE_DIR=1`). Removed the env var, used `--no-cache-dir`; pinned
   rmsd 1.4, tikzplotlib 0.9.8, rospkg 1.4.0, catkin_pkg 0.4.24 (lets `rospy` run under Python 3.6).
4. `catkin_make` built all packages without errors in ~70 s.
5. Wrote `docker/run_demo.sh` (detectors, optimizer examples, ROS pipeline), `docker/run_main.py`
   (Agg backend; `plt.show()` saves figures to /out), `docker/check_board.py` (4 points forming the
   0.24 m square), `docker/check_rmse.py` (compare with README values, tolerance max(0.002, 5%)).
6. Run 1: everything matched except the ROS step: the server's RMSE lines were missing from the log
   (stdout buffering of the backgrounded `server.py`). Added `PYTHONUNBUFFERED=1`.
7. Run 2: ROS step printed `RMSE radar to velodyne = 1.58461`, `left to velodyne = 0.02387`,
   `left to radar = 1.58885` (README: 0.01460 / 0.02386 / 0.02211). Investigation: the radar points in
   `example_data.yaml` have z = 4..10 (RCS values; the server has a commented-out `#rcs = pcl[2, :]`),
   while `server.py` now uses `Xr = pcl` (3D) whenever z is non-zero, and the current
   `radar_detector` writes `point.z = detection.position.z` (0 for a 2D radar). So the example file
   predates the change.
8. Run 3: the demo now runs the YAML as shipped (informational, camera-lidar still checked) and a
   copy with radar z = 0 (gated). Result PASS, 153 s on 3 CPUs.

## Result

```
[demo] lidar_detector: centroid (0.029, 4.000, -0.902) m, sides [0.235, 0.236, 0.251, 0.254] m, diagonals [0.338, 0.352] m -> OK
[demo] mono_detector(example_image1): centroid (0.289, 0.998, 4.128) m, sides [0.24, 0.24, 0.24, 0.24] m, diagonals [0.339, 0.339] m -> OK
[demo] mono_detector(example_image2): centroid (1.037, 0.914, 3.348) m, sides [0.24, 0.24, 0.24, 0.24] m, diagonals [0.339, 0.339] m -> OK
[demo] FCPE                   camera1->lidar1        README 0.01525  got 0.01525  OK
[demo] FCPE                   lidar1->radar1         README 0.01427  got 0.01427  OK
[demo] FCPE                   camera1->radar1        README 0.02111  got 0.02111  OK
  (MCPE: 0.01525 / 0.01965 / 0.02642; PSE: 0.01525 / 0.01976 / 0.02649; no README reference)
[demo] FCPE_with_errors       camera1->lidar1        README 0.99894  got 0.99894  OK
[demo] FCPE_with_errors       lidar1->radar1         README 1.36084  got 1.36084  OK
[demo] FCPE_with_errors       camera1->radar1        README 0.94077  got 0.94077  OK
[demo] FCPE_ignore            camera1->lidar1        README 0.01545  got 0.01545  OK
[demo] FCPE_ignore            lidar1->radar1         README 0.01413  got 0.01413  OK
[demo] FCPE_ignore            camera1->radar1        README 0.02102  got 0.02102  OK
[demo] MCPE_4sensors          camera1->lidar1        README 0.01525  got 0.01525  OK
[demo] MCPE_4sensors          lidar1->radar1         README 0.01965  got 0.01965  OK
[demo] MCPE_4sensors          radar2->lidar1         README 0.01276  got 0.01276  OK
[demo] MCPE_4sensors          camera1->radar1        README 0.02642  got 0.02642  OK
[demo] MCPE_4sensors          camera1->radar2        README 0.00271  got 0.00271  OK
[demo] MCPE_4sensors          radar2->radar1         README 0.02642  got 0.02642  OK
--- ROS pipeline, example_data.yaml as shipped:
RMSE  radar to velodyne =  1.58461
RMSE  left to velodyne =  0.02387
RMSE  left to radar =  1.58885
--- ROS pipeline, radar z -> 0:
[demo] ROS_FCPE               velodyne->radar        README 0.01460  got 0.01459  OK
[demo] ROS_FCPE               velodyne->left         README 0.02386  got 0.02386  OK
[demo] ROS_FCPE               left->radar            README 0.02211  got 0.02212  OK
[demo] RESULT: PASS
```

Figures (3D plots of sensor poses and board detections, like the README figures) and the result
`<sensor>.yaml` / `<sensor>.launch` files are written to `/out`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tudelft-iv__multi_sensor_calibration.git
cd tudelft-iv__multi_sensor_calibration
docker build --progress=plain -t osrr/tudelft-iv__multi_sensor_calibration:demo .
mkdir -p out
docker run --rm -v $PWD/out:/out osrr/tudelft-iv__multi_sensor_calibration:demo
# expect "[demo] RESULT: PASS" after ~2-3 minutes; logs and figures in ./out (owned by root)
```

On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used.

## Limitations / notes

- Only the bundled data is used: no rosbags with raw lidar/radar/camera streams are released, so the
  paper's real-vehicle experiments (and the radar/stereo detector nodes on live data) are not
  re-run; the stereo and radar detectors are built but not exercised (no sample input bundled).
- The optimizer examples reproduce the README exactly; the paper's tables (e.g. comparisons of
  configurations versus number of board locations) are not re-derived.
- `example_data.yaml` radar entries carry RCS in `z`; with the current `server.py` this must be
  zeroed to reproduce the README ROS example (upstream data/code mismatch, not a container issue).
- PSE (mode 0) is the slowest step (~1 min); total demo 153 s with `--cpus=3`.
