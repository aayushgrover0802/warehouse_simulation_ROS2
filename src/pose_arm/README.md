# pose_arm — webcam pose → simulated Franka Panda (ROS 2 Humble)

```
camera_node ──/image_raw──► pose_estimator_node ──/human_arm/keypoints──► arm_mapper_node
 (OpenCV)                    (MediaPipe Pose)                              (frame map + One-Euro filter)
                                                                                  │
                                                          /arm/target_pose ◄──────┘
                                                                  │
                                                          panda_sim_node  (PyBullet + IK)
                                                                  │
                                                  /joint_states, /arm/ee_pose
```

## 1. Install (Ubuntu 22.04 + ROS 2 Humble, Python 3.10)

```bash
sudo apt install python3-pip python3-dev build-essential
# Pins matter: newer MediaPipe removed the `mp.solutions` API, and NumPy 2.x breaks
# Humble's apt packages.
pip3 install "mediapipe==0.10.14" "numpy<2" pybullet   # pybullet compiles, ~3-5 min
```

## 2. Build

```bash
mkdir -p ~/ros2_ws/src && cp -r pose_arm ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select pose_arm --symlink-install
source install/setup.bash
```

## 3. Run

Step A — no camera, synthetic arm (checks mapper + simulator):
```bash
ros2 launch pose_arm fake_demo.launch.py
```
The green sphere is the commanded target; the Panda's gripper should follow it.

Step B — real webcam:
```bash
ros2 launch pose_arm pose_arm.launch.py                 # right arm, /dev/video0
ros2 launch pose_arm pose_arm.launch.py arm:=left device_id:=1
```
Stand 1.5–2 m back so your shoulder, elbow and wrist are all in frame. Keep the
forearm raised in front of you to start, then reach / raise / move sideways.

## 4. Handy checks

```bash
ros2 topic hz /human_arm/keypoints          # pose rate
ros2 topic echo /pose/latency_ms            # camera → keypoints latency
ros2 topic echo /human_arm/elbow_angle      # degrees
ros2 topic pub -r 10 /arm/gripper_cmd std_msgs/Float32 "{data: 0.0}"   # close gripper
```

## 5. Tuning (parameters of `arm_mapper_node`)

| Symptom | Fix |
|---|---|
| Robot moves the wrong way on one axis | `signs: [1.0, -1.0, 1.0]` etc. |
| Robot sits too low/high at your neutral pose | change `neutral` (your wrist relative to shoulder, robot frame) |
| Needs too much / too little arm motion | `gain` |
| Jittery | lower `mincutoff` (more smoothing); laggy → raise it or `beta` |

Example: `ros2 run pose_arm arm_mapper_node --ros-args -p gain:=1.5 -p "signs:=[1.0,-1.0,1.0]"`
