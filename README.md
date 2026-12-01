# Pose-controlled warehouse mobile manipulator (ROS 2 Humble)

A TurtleBot-style differential-drive base carrying a Franka Panda arm works in a
simulated warehouse. You pick a box with your own arm and hand in front of a
webcam, send the robot to a shelf, and it plans a path on a map it built with
SLAM, localizes itself, docks, and you place the box by hand.

```
webcam -> MediaPipe Pose + Hands -> arm target + gripper (open hand / fist)
                                  -> gesture commands (free hand, N fingers)
mission manager -> Nav2 (AMCL on the SLAM map, NavFn planner, pure-pursuit)
                -> lidar docking -> hand control at the station
PyBullet warehouse: base + Panda, 2D lidar, wheel odometry with drift
```

## Packages

| Package | What it contains |
| --- | --- |
| `pose_arm` | Webcam, MediaPipe Pose + Hands, arm mapping (your original project, extended with gripper and command gestures) |
| `warehouse_sim` | PyBullet warehouse, mobile manipulator, simulated lidar, odometry, TF, grasping, scripted pick/place; ground-truth map generator |
| `warehouse_nav` | slam_toolbox and Nav2 parameters, stations, mapping tour, lidar docking, mission manager, `mission` command tool |
| `warehouse_bringup` | `mapping.launch.py`, `mission.launch.py`, RViz configuration |

## Nodes and topics

| Node | Subscribes | Publishes |
| --- | --- | --- |
| `warehouse_sim_node` | `/cmd_vel`, `/cmd_vel_dock`, `/cmd_vel_teleop`, `/arm/target_pose`, `/arm/gripper_cmd`, `/arm/mode`, `/arm/auto_cmd` | `/scan`, `/odom`, `/tf` (odom→base_footprint), `/tf_static`, `/joint_states`, `/sim/events`, `/sim/status`, `/sim/ground_truth` |
| `slam_toolbox` (mapping) | `/scan`, TF | `/map`, TF map→odom |
| Nav2 (mission) | `/map`, `/scan`, `/odom`, TF | TF map→odom (AMCL), `/plan`, `/cmd_vel`, action `/navigate_to_pose` |
| `map_explorer` | `/scan`, TF | `/cmd_vel`; saves the map at the end |
| `mission_manager` | `/mission/command`, `/operator/gesture`, `/sim/events`, `/sim/status`, `/scan`, `/odom` | `/mission/state`, `/mission/stations`, `/arm/mode`, `/arm/auto_cmd`, `/cmd_vel_dock`; Nav2 action client |
| `camera_node` | – | `/image_raw` |
| `pose_estimator_node` | `/image_raw`, `/mission/state` | `/human_arm/keypoints`, `/arm/gripper_cmd`, `/operator/gesture`, `/pose/debug_image` |
| `arm_mapper_node` | `/human_arm/keypoints` | `/arm/target_pose` (frame `panda_link0`) |

TF tree: `map → odom → base_footprint → base_link → {laser_link, panda_link0}`.
Velocity priority in the simulator: keyboard teleop > docking > Nav2.

## 1. Install (once)

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
                 ros-humble-rviz2 python3-yaml
# same isolated Python env as the original project (MediaPipe 0.10.14 needs NumPy < 2)
python3 -m venv --system-site-packages ~/pose_venv
PYTHONNOUSERSITE=1 ~/pose_venv/bin/python3 -m pip install "mediapipe==0.10.14" "numpy<2" pybullet
```

## 2. Build

```bash
cd ~/warehouse_ws            # this folder
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source scripts/env.sh        # sources install/ and exposes the venv to ROS
```

Run `source scripts/env.sh` in every new terminal.

## 3. Build the map with SLAM

```bash
ros2 launch warehouse_bringup mapping.launch.py
```

The robot turns once on the spot, then drives a 15-waypoint tour of the aisles
(about 2–3 minutes) while slam_toolbox builds the map in RViz. When it is back
at home it saves `~/maps/warehouse_map.yaml` and `.pgm`.

To drive yourself: `explore:=false`, click the PyBullet window, use the arrow
keys, then `ros2 run warehouse_nav save_map ~/maps/warehouse_map`.

## 4. Run missions

```bash
ros2 launch warehouse_bringup mission.launch.py map:=$HOME/maps/warehouse_map.yaml
```

Without `map:=` the ground-truth map shipped in `warehouse_nav/maps` is used.
`use_camera:=false` runs without the webcam (use the scripted `pick`/`place`).

The robot starts at `home`. AMCL starts with the robot's pose at the map origin.
In a second terminal:

```bash
ros2 run warehouse_nav mission goto pickup    # drive to the pickup counter
#   -> hand control switches on: move your arm over a box, make a FIST to grip
ros2 run warehouse_nav mission goto shelf_A   # arm folds, robot drives and docks
#   -> move the box over the shelf, CLOSE then OPEN your hand to release
ros2 run warehouse_nav mission goto home
ros2 run warehouse_nav mission                # interactive prompt
```

| Command | Effect |
| --- | --- |
| `goto <station>` | stations: `home`, `pickup`, `shelf_A`, `shelf_B`, `shelf_C` (edit `warehouse_nav/config/stations.yaml`) |
| `pick` / `place` | scripted arm routine at the current station (fallback without camera) |
| `teleop` / `stow` | hand control on / arm folded |
| `cancel` | stop the current mission |

### Gestures

| Hand | Gesture | Effect |
| --- | --- | --- |
| Arm you track (default right) | open hand / fist | gripper open / closed (only while hand control is on) |
| Free hand, raised above your shoulder | hold 1–4 fingers for 2 s | goto `pickup` / `shelf_A` / `shelf_B` / `shelf_C` |
| Free hand, raised | fist for 2 s | goto `home` |

The gripper reacts to *changes* of your hand (open→fist, fist→open). Relaxing
your hand while the robot drives does not drop the box, and a release is
refused while the arm is still swinging out of the carry pose.

## How each part works

* **Mapping:** slam_toolbox (online async, Ceres back end, loop closing)
  matches each lidar scan against the map built so far and corrects the
  drifting wheel odometry; it publishes `map → odom`.
* **Localization:** AMCL, a particle filter, matches scans against the saved
  map and publishes `map → odom`. The particles are shown in RViz.
* **Path planning:** Nav2's NavFn (A*) global planner on a costmap built from
  the map plus live lidar; Regulated Pure Pursuit follows the path.
* **Docking:** Nav2 stops 0.5 m before a station; the mission manager then
  creeps forward on the lidar until the counter/shelf face is 0.40 m away,
  squaring up with the ±10° beams. Tested docking accuracy in the simulator:
  within 8 cm and 1° at all four stations.
* **Arm:** the arm target is in `panda_link0`, which rides on the base, so the
  same pose mapping as the original project works at every station.

## Simulation choices you should know about

* **Base motion is kinematic.** The base is moved from `(v, ω)` commands and
  checked against collisions with walls and racks; it has no wheel physics.
  The arm, gripper and boxes are fully simulated.
* **Grasp assist.** When the gripper closes with a box between the fingers,
  the box is fixed to the hand with a constraint, because friction-only
  grasping in PyBullet is unreliable.
* **Wheel odometry drifts on purpose** (2% velocity noise and a small yaw
  bias) so SLAM and AMCL have something to correct. Change it with the
  `odom_noise` and `odom_yaw_bias` parameters of `warehouse_sim_node`.
* **The base is TurtleBot-style, not a TurtleBot 3.** A TurtleBot 3 is too
  small to carry a Panda, so this is a round differential-drive base with
  radius 0.28 m.
* The lidar is a 360-ray, 12 m, 10 Hz ring at 0.20 m height. It cannot see
  objects lower than that, such as a box dropped on the floor.

## Troubleshooting

* `No module named mediapipe / pybullet`: run `source scripts/env.sh` first.
* Nav2 says the goal failed or AMCL does not converge: in RViz use
  *2D Pose Estimate* to set the robot's pose, then resend the command.
* Robot drives into a shelf corner while docking: increase
  `dock_distance` in `stations.yaml`.
* Camera preview does not open: `ros2 run rqt_image_view rqt_image_view`, pick `/pose/debug_image`.
* Ground-truth map again: `ros2 run warehouse_sim make_gt_map --out ~/maps/warehouse_gt`.
