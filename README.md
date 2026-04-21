# 🤖 Autonomous Stair Climbing Robot
 
A ROS 2 (Humble) simulation of a 6-wheeled autonomous robot capable of detecting and climbing stairs of varying height and width using IMU-based pitch sensing, LiDAR detection, and a state-machine controller — simulated in Gazebo Classic with visualization in RViz2.
 
---
 
## 📽️ Project Overview
 
| Field | Details |
|---|---|
| **Course** | Mobile Autonomous Robotics |
| **Platform** | ROS 2 Humble · Gazebo Classic · Ubuntu 22.04 |
| **Simulation** | Gazebo + RViz2 |
| **Robot** | 6-wheel skid-steer with suspension |
| **Sensors** | 360° LiDAR, IMU (100 Hz), Odometry |
| **Stairs** | 7 steps — heights 6/9/12/10/14/8/16 cm, varying widths |
 
---
 
## 🧠 How It Works
 
The robot uses a **pitch-based state machine** to autonomously navigate and climb stairs:
 
```
APPROACH → CLIMBING → STEP_PUSH → LANDING → DONE
```
 
- **APPROACH** — drives forward at cruise speed, correcting yaw drift using IMU; switches state when LiDAR detects a stair within 0.6 m
- **CLIMBING** — monitors IMU pitch; adapts speed based on incline angle
- **STEP_PUSH** — fires a high-torque burst (0.65 m/s) when pitch spikes, to clear the step riser
- **LANDING** — cruises slowly once pitch flattens, watching for the next step or the top platform
- **DONE** — stops when odometry X position exceeds the top landing threshold
Physics tuning that makes climbing reliable:
- Wheel friction μ = 3.0 (front/mid/rear all six wheels)
- ODE solver at 1000 Hz with ERP = 0.8
- Max wheel torque = 120 Nm
- `minDepth = 0.002` prevents wheels clipping through stair edges
---
 
## 📁 Project Structure
 
```
stair_ws/
└── src/
    └── stair_climber_robot/
        ├── stair_climber_robot/
        │   ├── stair_climber.py      # Autonomous climbing controller
        │   ├── stair_detector.py     # Diagnostic stair detection node
        │   └── __init__.py
        ├── urdf/
        │   └── robot.urdf.xacro      # 6-wheel robot model with sensors
        ├── worlds/
        │   └── staircase.world       # 7-stair Gazebo world
        ├── launch/
        │   ├── stair_climbing.launch.py   # Main launch (auto mode)
        │   ├── teleop.launch.py           # Manual keyboard control
        │   └── display.launch.py          # RViz model viewer only
        ├── config/
        │   └── robot.rviz            # RViz2 configuration
        ├── package.xml
        └── setup.py
```
 
---
 
## ⚙️ Prerequisites
 
Ubuntu 22.04 with ROS 2 Humble installed. Then install dependencies:
 
```bash
sudo apt update && sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions
```
 
---
 
## 🚀 How to Run
 
### 1. Clone and build
 
```bash
git clone <your-repo-url> ~/stair_ws
cd ~/stair_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select stair_climber_robot
source install/setup.bash
```
 
### 2. Run autonomous mode (robot climbs on its own)
 
```bash
source /opt/ros/humble/setup.bash
source ~/stair_ws/install/setup.bash
ros2 launch stair_climber_robot stair_climbing.launch.py
```
 
Gazebo and RViz2 will open. After ~8 seconds the robot starts moving autonomously toward and up the stairs.
 
### 3. Run manual/teleop mode
 
**Terminal 1** — launch Gazebo with robot:
```bash
ros2 launch stair_climber_robot teleop.launch.py
```
 
**Terminal 2** — keyboard control:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Use `i` to go forward, `,` to brake, `j` / `l` to turn.
 
### 4. View robot model only (no simulation)
 
```bash
ros2 launch stair_climber_robot display.launch.py
```
 
---
 
## 🔍 Monitoring & Debugging
 
Open additional terminals after launching to observe the robot's state:
 
```bash
# Watch stair detection status (step count, pitch, position)
ros2 topic echo /stair_status
 
# Watch IMU pitch live
ros2 topic echo /imu
 
# Watch odometry position
ros2 topic echo /odom
 
# Manually send a drive command to verify plugin is loaded
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"
 
# List all active topics
ros2 topic list
```
 
---
 
## 🛠️ Troubleshooting
 
| Problem | Fix |
|---|---|
| `Unable to parse robot_description as yaml` | Ensure launch file uses `ParameterValue(Command(['xacro ', urdf]), value_type=str)` |
| Robot spawns but doesn't move | Run the manual `topic pub` test above to verify the diff drive plugin loaded |
| Gazebo crashes on launch | Run `killall -9 gzserver gzclient` then relaunch |
| Robot tips over on stairs | Reduce `APPROACH_SPEED` in `stair_climber.py` to `0.35` |
| Build fails — missing xacro | `sudo apt install ros-humble-xacro` |
 
---
 
## 👥 Team Contributions
 
### Piyush — Autonomous Controller
 — Project Lead & Integration
- Overall system architecture and integration of all modules
- Robot URDF design: chassis geometry, 6-wheel layout, suspension joints, visual appearance
- Physics tuning: wheel friction coefficients, ODE solver parameters, contact properties
- Final testing, debugging and ensuring end-to-end simulation works
### Priyanka — World Design & Environment
- Designed the `staircase.world` Gazebo environment
- Calculated and placed all 7 stairs with varying heights (6–16 cm) and widths (20–32 cm)
- Built the approach floor, top landing platform, and side guide walls
- Tuned stair surface friction and contact parameters for reliable climbing
### Prathama — Autonomous Controller
- Implemented `stair_climber.py` — the full pitch-based state machine (APPROACH → CLIMBING → STEP_PUSH → LANDING → DONE)
- Developed the LiDAR-based stair detection logic using front-facing scan segment filtering
- Tuned speed profiles, push duration, and pitch thresholds for all 7 stair geometries
- Implemented yaw correction during approach for straight-line tracking
### Preksha — Sensors, Launch & RViz
- Integrated IMU and LiDAR Gazebo plugins into the URDF
- Wrote all three launch files (`stair_climbing`, `teleop`, `display`)
- Configured the RViz2 display (`robot.rviz`) with robot model, TF, odometry trail, and laser scan
- Implemented `stair_detector.py` diagnostic node for real-time step counting and status publishing
---
 
## 📊 Robot Specifications
 
| Component | Specification |
|---|---|
| Chassis | 70 × 45 × 12 cm, 15 kg, orange |
| Wheels | 6 × (radius 10 cm, width 8 cm), μ = 3.0 |
| Drive | Skid-steer, max torque 120 Nm |
| IMU | 100 Hz, Gaussian noise σ = 0.009 rad/s |
| LiDAR | 360°, 20 Hz, range 0.1–8.0 m |
| Stair range | Height 6–16 cm · Width 20–32 cm |
 
---
 
## 📄 License
 
Apache 2.0 — see `package.xml`