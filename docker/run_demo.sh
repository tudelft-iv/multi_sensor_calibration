#!/bin/bash
# Headless demo of multi_sensor_calibration (see Dockerfile header). Prints "[demo] RESULT: PASS|FAIL".
set -u
source /catkin_ws/devel/setup.bash
REPO=/catkin_ws/src/multi_sensor_calibration
D=$REPO/docker
OUT=${OUT:-/out}; mkdir -p "$OUT"
FAIL=0
step() { echo; echo "================ [demo] $* ================"; }
check() { if "$@"; then :; else FAIL=1; echo "[demo] check failed: $*"; fi; }

# 1. lidar detector on the bundled point cloud
step "1. lidar_detector_cli on lidar_detector/example/lidar.pcd"
rosrun lidar_detector lidar_detector_cli $REPO/lidar_detector/example/lidar.pcd \
    $REPO/lidar_detector/config/config.yaml $OUT/lidar_pattern.yaml 2>&1 | grep -v "^$" | tail -5
cat $OUT/lidar_pattern.yaml
check python3 $D/check_board.py lidar_detector $OUT/lidar_pattern.yaml

# 2. mono detector on the bundled images
for img in example_image1 example_image2; do
  step "2. mono_detector_cli on mono_detector/data/$img.png"
  rosrun mono_detector mono_detector_cli $REPO/mono_detector/data/$img.png \
      $REPO/mono_detector/config/image_processing.yaml $REPO/mono_detector/config/intrinsics.ini \
      $REPO/mono_detector/config/object_points.yaml $OUT/mono_$img.yaml > $OUT/mono_$img.log 2>&1
  sed -n '/transformed object points/,/Isometry/p' $OUT/mono_$img.log
  check python3 $D/check_board.py "mono_detector($img)" $OUT/mono_$img.yaml
done

# 3. optimizer on the bundled CSV detections (README examples)
cd $REPO/optimization
E=data/example_data
opt() {  # opt <name> <args...>
  local name=$1; shift
  step "3. optimizer: $name"
  echo "python3 src/main.py $* --output-directory $OUT/results_$name --visualise"
  mkdir -p $OUT/results_$name
  FIG_PREFIX=$OUT/fig_$name timeout 600 python3 $D/run_main.py src/main.py "$@" \
      --output-directory $OUT/results_$name --visualise > $OUT/opt_$name.log 2>&1
  local rc=$?
  grep -E "Optimizing|terminated|RMSE|figure saved|Error|error" $OUT/opt_$name.log | grep -v "Error per item" | head -20
  [ $rc -eq 0 ] || { echo "[demo] $name: exit code $rc"; tail -20 $OUT/opt_$name.log; FAIL=1; }
}
opt FCPE --lidar $E/lidar.csv --camera $E/camera.csv --radar $E/radar.csv --calibration-mode 3
check python3 $D/check_rmse.py $OUT/opt_FCPE.log FCPE "camera1 to lidar1=0.01525" "lidar1 to radar1=0.01427" "camera1 to radar1=0.02111"
opt MCPE --lidar $E/lidar.csv --camera $E/camera.csv --radar $E/radar.csv --calibration-mode 2
check python3 $D/check_rmse.py $OUT/opt_MCPE.log MCPE
opt PSE --lidar $E/lidar.csv --camera $E/camera.csv --radar $E/radar.csv --calibration-mode 0
check python3 $D/check_rmse.py $OUT/opt_PSE.log PSE
opt FCPE_with_errors --lidar $E/lidar_with_error.csv --camera $E/camera.csv --radar $E/radar_with_error.csv \
    --calibration-mode 3 --sensors_to_number radar1 --plot_correspondence radar1 lidar1
check python3 $D/check_rmse.py $OUT/opt_FCPE_with_errors.log FCPE_with_errors "camera1 to lidar1=0.99894" "lidar1 to radar1=1.36084" "camera1 to radar1=0.94077"
opt FCPE_ignore --lidar $E/lidar_with_error.csv --camera $E/camera.csv --radar $E/radar_with_error.csv \
    --ignore_file $E/ignored_measurements.yaml --calibration-mode 3 --sensors_to_number radar1 --plot_correspondence radar1 lidar1
check python3 $D/check_rmse.py $OUT/opt_FCPE_ignore.log FCPE_ignore "camera1 to lidar1=0.01545" "lidar1 to radar1=0.01413" "camera1 to radar1=0.02102"
opt MCPE_4sensors --lidar $E/lidar.csv --camera $E/camera.csv --radar $E/radar.csv --radar $E/radar_3D.csv --calibration-mode 2
check python3 $D/check_rmse.py $OUT/opt_MCPE_4sensors.log MCPE_4sensors "camera1 to lidar1=0.01525" "lidar1 to radar1=0.01965" \
    "radar2 to lidar1=0.01276" "camera1 to radar1=0.02642" "camera1 to radar2=0.00271" "radar2 to radar1=0.02642"

# 4. full ROS pipeline: accumulator + optimizer server, README "Accumulator with Optimizer" example
step "4. ROS pipeline: roscore + accumulator + optimizer server.py (example_data.yaml)"
roscore > $OUT/roscore.log 2>&1 &
for i in $(seq 30); do rosnode list >/dev/null 2>&1 && break; sleep 1; done
rosrun accumulator accumulator > $OUT/accumulator.log 2>&1 &
PYTHONUNBUFFERED=1 rosrun optimization server.py > $OUT/server.log 2>&1 &
for i in $(seq 60); do rosservice list 2>/dev/null | grep -q /optimizer/optimize && rosservice list | grep -q /accumulator/load && break; sleep 1; done
ros_opt() {  # ros_opt <name> <yaml>: load detections into the accumulator, call optimize, keep the server log part
  local name=$1 yaml=$2 n0
  n0=$(wc -l < $OUT/server.log)
  echo "rosservice call /accumulator/load $yaml ; rosservice call /accumulator/optimize"
  rosservice call /accumulator/load "data: {data: '$yaml'}"
  timeout 600 rosservice call /accumulator/optimize
  sleep 3
  tail -n +$((n0 + 1)) $OUT/server.log > $OUT/server_$name.log
  grep -E "Optimizing|terminated|RMSE|Saving figure|rror" $OUT/server_$name.log | grep -v "Error per item"
}
# 4a. example_data.yaml as shipped. Its radar points carry the RCS in z (format of an older radar
#     detector); the current server.py treats a non-zero z as a 3D radar position, so the radar fit
#     is expected to be off here (informational, not part of PASS/FAIL).
ros_opt asis $REPO/accumulator/data/example_data.yaml
python3 $D/check_rmse.py $OUT/server_asis.log ROS_asis "velodyne to left=0.02386" \
  || echo "[demo] NOTE: example_data.yaml as shipped does not reproduce the README radar RMSE (radar z = RCS, see log)"
# 4b. same file with radar z set to 0 (what the current radar_detector publishes for a 2D radar)
python3 - "$REPO/accumulator/data/example_data.yaml" "$OUT/example_data_radar2d.yaml" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
for loc in d["/radar_detector/radar_pattern"]:
    for p in loc["points"]:
        p["z"] = 0.0
yaml.safe_dump(d, open(sys.argv[2], "w"))
print("[demo] wrote %s (radar z -> 0)" % sys.argv[2])
PY
ros_opt radar2d $OUT/example_data_radar2d.yaml
check python3 $D/check_rmse.py $OUT/server_radar2d.log ROS_FCPE "velodyne to radar=0.01460" "velodyne to left=0.02386" "left to radar=0.02211"
ls $REPO/optimization/results 2>/dev/null | head -20
cp -r $REPO/optimization/results $OUT/results_ros 2>/dev/null
kill %3 %2 %1 2>/dev/null; wait 2>/dev/null

echo
if [ $FAIL -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $FAIL
