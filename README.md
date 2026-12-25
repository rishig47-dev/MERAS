# AeroReID: a drone that finds, follows and locates one enrolled person

ROS 2 Humble + PX4 workspace. The drone takes off by itself, maps the area with SLAM, looks for people, decides
with deep-learning **person re-identification (ReID)** whether one of them is the enrolled target, follows him,
reports and speaks his coordinates, flies home and lands.

New here? Read [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) first: simple words, small worked numbers.
For experiments, viva questions and ethics: [docs/RESEARCH.md](docs/RESEARCH.md).

## What is tested and what is not

| Part | Status |
|---|---|
| Build with ROS 2 Humble and the official `px4_msgs` (release/1.15) | Built and run |
| Full mission in the built-in simulator: real ReID network, tracker, RTAB-Map, planner, mission | Flown, results below |
| Unit tests | All 48 pass, including 8 short simulated flights |
| ReID training, evaluation, ONNX export | Run on a small **cartoon** dataset, on a CPU |
| ReID accuracy on real people | **Not done.** Needs Market-1501 or MSMT17 and a GPU |
| YOLO detector | Output decoding is unit-tested; the real network was not run |
| PX4 SITL + Gazebo, `setup_ubuntu.sh`, Docker image | Written against the PX4 v1.15.4 sources, **not run** |
| Flight without GNSS (`visual_odometry:=true`), RealSense, real drone | **Not run** |

`models/synthetic_demo/reid.onnx` recognises cartoon people only. **Do not use it on a real drone, and do not
report its scores as ReID results.**

## 1. Try it first (no GPU, no Gazebo; the first build can take 10 minutes or more)

    ./scripts/setup_ubuntu.sh          # Ubuntu 22.04 with ROS 2 Humble installed
    ./scripts/run_mini_sim.sh 1        # the number is the random seed

Watch it with `rviz2 -d src/aeroreid_bringup/rviz/aeroreid.rviz`. To record and plot a flight, run
`python3 scripts/record_run.py run1` in a second terminal (after `source install/setup.bash`).

![One simulated flight](docs/example_flight.png)

### Results of the final version (6 consecutive flights, seeds 1 to 6)

| Seed | Target reported | Position error (m) | SLAM RMSE (m) | Odometry RMSE (m) | Landing offset (m) | Closest wall (m) | Closest person (m) |
|---|---|---|---|---|---|---|---|
| 1 | yes, correct person | 0.26 | 0.42 | 0.80 | 0.08 | 0.36 | 0.68 |
| 2 | yes, correct person | 0.64 | 0.40 | 0.09 | 0.60 | 0.40 | 2.01 |
| 3 | yes, correct person | 0.29 | 0.29 | 0.43 | 0.28 | 0.38 | 0.14 |
| 4 | yes, correct person | 0.26 | 0.28 | 0.52 | 0.49 | 0.42 | 1.63 |
| 5 | yes, correct person | 0.38 | 0.37 | 0.39 | 0.82 | 0.14 | 1.28 |
| 6, target absent | no report (correct) | - | 0.25 | 2.52 | 0.08 | 0.25 | 0.83 |

No other person was ever confirmed as the target. Wall and person distances are measured from the drone's
centre. The simulated detector uses the true boxes plus noise, misses and false alarms, and the people are
cartoons, so these numbers check the **software**, not real-world ReID accuracy. Six flights are too few for
statistics.

**Open problem: wall clearance.** An X500 reaches roughly 0.38 m from its centre to the propeller tips. In flight 5
(0.14 m) it would have hit a wall, and in some others it would have come very close. The reason: the SLAM map was
wrong by about 0.4 m, the planning margin `robot_radius` is 0.5 m, and one forward camera cannot see walls at the side.
Before a real flight, add side distance sensors or a lidar and raise `robot_radius` (0.8 m or more). A larger
value also closes narrow doorways, so test it in simulation first.

## 2. Train the real ReID model (GPU)

    cd reid_training && pip install -r requirements.txt
    python train.py    --config configs/market1501_r50.yaml --root /data/market1501 --out runs/r50
    python evaluate.py --checkpoint runs/r50/best.pt --kind market1501 --root /data/market1501 --rerank --out runs/r50/eval.json
    python export_onnx.py --checkpoint runs/r50/best.pt --eval runs/r50/eval.json --out ../models/reid.onnx

This writes `reid.onnx` (the network) and `reid.json` (its measured score distributions, which set the
yes/no limits on the drone). For Jetson-class computers use `drone_finetune_r18.yaml` with your own images.

## 3. Enrol the target

Put 5 to 20 cropped full-body photos (front, back, sides, same clothes) in one folder per person, and pass the
parent folder as `gallery_dir`. The folder name becomes the identity:

    gallery/rishi/1.jpg  gallery/rishi/2.jpg ...

Only enrol people who have agreed in writing.

## 4. PX4 + Gazebo

    ./scripts/setup_ubuntu.sh --px4                  # once; takes a while
    ./scripts/get_detector.sh                        # YOLO11n -> models/yolo11n.onnx
    ./scripts/run_px4_gazebo.sh                      # terminal 1
    source install/setup.bash                        # terminal 2
    ros2 launch aeroreid_bringup gazebo.launch.py detector_model:=$PWD/models/yolo11n.onnx \
         reid_model:=$PWD/models/reid.onnx gallery_dir:=$PWD/gallery
    ros2 service call /mission/start std_srvs/srv/Trigger      # terminal 3: take-off

For the gallery, take screenshots of one of the Gazebo people from different sides.

## 5. Real drone

Do this only after many clean Gazebo flights, first with propellers off, then tethered or in a net.

    ros2 launch aeroreid_bringup hardware.launch.py detector_model:=... reid_model:=... gallery_dir:=... \
         camera_xyz:="0.12 0.0 0.05" camera_pitch:=0.35      # measure these on your frame

Set these PX4 parameters. Without the first two, PX4 does **not** land when the computer crashes:

| Parameter | Value | Why |
|---|---|---|
| `COM_OF_LOSS_T` | 1.0 | Computer silent for 1 s = failsafe |
| `COM_OBL_RC_ACT` | 4 (Land) | What to do then |
| `GF_ACTION`, `GF_MAX_HOR_DIST` | your site | Second geofence inside PX4 |
| `COM_LOW_BAT_ACT` | your choice | Second battery guard inside PX4 |
| `UXRCE_DDS_SYNCT` | 1 | Clock sync on hardware (0 only in Gazebo) |

A safety pilot must hold the RC. Switching flight mode takes control away from the software at once.

**Blind spots.** One forward camera cannot see people beside or behind the drone. In simulation most of the very
close passes involved a person who had been out of view for a while. Before flying near people, add propeller guards
and side/rear sensing (for example a 360-degree lidar), or keep people out of the area.

## Topics and services

| Name | Type | Meaning |
|---|---|---|
| `/target_report` | `TargetReport` | Final coordinates, uncertainty, evidence |
| `/persons` | `TrackedPersonArray` | Every tracked person: identity state, score, position |
| `/mission_status` | `MissionStatus` | State, reason, battery |
| `/map`, `/planned_path`, `/debug_image` | standard | For RViz |
| `/mission/start`, `/mission/abort` | `Trigger` | Start; stop and fly home |
| `/perception/enroll` | `EnrollTarget` | Add a person while running |

Every flight also writes a JSON log to `~/aeroreid_logs`. All settings are in
`src/aeroreid_bringup/config/aeroreid.yaml`.

## Folders

    reid_training/              network, losses, augmentation, training, evaluation, export
    src/aeroreid_perception/    detector, ReID on the drone, tracker, SPRT, 3D position
    src/aeroreid_mission/       mission states, planner, safety, PX4 link, speaker
    src/aeroreid_interfaces/    messages and services
    src/aeroreid_sim/           small simulator
    src/aeroreid_bringup/       launch files, settings, RViz, Gazebo world and drone model
    scripts/  docs/  docker/  models/

The code has no licence restrictions beyond Apache-2.0, but Ultralytics YOLO is AGPL-3.0 and most ReID datasets
allow research use only.
