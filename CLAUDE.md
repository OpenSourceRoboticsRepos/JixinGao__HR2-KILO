# CLAUDE.md

## What it is
HR2-KILO (RA-L 2025): high-rate, robust kinematic-inertial-LiDAR odometry for humanoid robots (Unitree G1 with Livox MID360).
A ROS 1 (Noetic) catkin package `hr2kilo` derived from Point-LIO: an error-state Kalman filter (IKFoM) with pointwise
LiDAR updates, IMU-as-measurement model and leg-kinematic (foot position/velocity) updates, plus online contact detection
from IMU acceleration fluctuation, foot positions and the history map (ground plane). No neural networks.

## Build (native)
Ubuntu 20.04 + ROS Noetic, PCL, Eigen, `livox_ros_driver` (only its CustomMsg is needed for bags). `catkin_make` in a workspace
containing this repo (the repo also ships a small `include/jsk_recognition_msgs` catkin package).

## Run
- `roslaunch hr2kilo mapping_mid360.launch` + `rosbag play <bag>` (HR2-KILO dataset, Google Drive link in README).
- `roslaunch hr2kilo mapping_velody16.launch` for the LIKO dataset.
- Inputs: `/livox/lidar` (livox CustomMsg; the bags say `livox_ros_driver2/CustomMsg`, same md5 as v1), `/livox/imu`,
  `/g1/joint_state` (foot pos/vel in LiDAR frame, left xyz then right xyz). Output: `/aft_mapped_to_init` (nav_msgs/Odometry),
  `/path`, clouds. `odometry/publish_odometry_without_downsample: true` publishes odometry after every point-update ("(H)" high-rate mode).
- `runtime_pos_log_enable` prints per-scan timing (`ave total` ms) and writes `Log/mat_out.txt`.

## Architecture
- `src/laserMapping.cpp`: node main loop, callbacks, contact detection (gait cycle, swing/stance references, ground plane), publishing.
- `src/Estimator.cpp/.h`: measurement models (LiDAR point-to-plane, IMU output model, kinematic updates).
- `src/IMU_Processing.*`: IMU init; `src/li_initialization.*`: sync of LiDAR/IMU/encoder buffers; `src/preprocess.*`: LiDAR drivers.
- `include/IKFoM`: on-manifold iterated EKF toolkit; `include/ivox`: incremental voxel map.
- `config/mid360.yaml`, `config/velody16.yaml`; `scripts/RealTimePlot.py` (matplotlib live plot, not used headless).

## Docker (replication)
- `Dockerfile` (root): `ros:noetic` + message-only `docker/livox_ros_driver` + FAST-LIO2 baseline (pinned commit 7cc4175, ikd-Tree e2e3f4e) + this repo; `catkin_make -j3`.
- `docker/fetch_data.sh DIR [seqs]`: downloads the public dataset bags (run 370 MB, spin 239 MB, short_corridor 1.3 GB, long_corridor 4.3 GB) with gdown.
- `docker/run_demo.sh [seqs]` (default CMD, seqs `run spin`): roscore on port 11564, for each seq and method (`hr2kilo`, `hr2kilo_H`, `fastlio2`)
  launches the headless launch file from `docker/launch/`, records the odometry, plays the bag at 1x, then `docker/eval_traj.py` prints the
  end-to-end (start=end) error, Z error, output rate; prints `[demo] RESULT: PASS|FAIL`.
- `docker build --progress=plain -t osrr/jixingao__hr2-kilo:demo .`
- `docker run --rm --name osrr_hr2kilo -e ROS_DOMAIN_ID=264 -v $DATA:/data osrr/jixingao__hr2-kilo:demo`

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/jixingao__hr2-kilo:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/jixingao__hr2-kilo:demo osrr/jixingao__hr2-kilo:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
