# MCT443s – Autonomous Mobile Robot (AMR)

A small robot car that drives alone. Course project of **MCT443s Design of Autonomous Systems**, Fall 2026, Ain Shams University.

![The real robot](docs/images/robot.jpg)

- **Task 1 – Lane following:** the robot drives 10 m inside one lane (black tape). It uses a camera and an IMU.
- **Task 2 – Obstacle avoidance:** two lanes and two boxes. The ultrasonic sensor starts each lane change.

The project has three versions of the same robot: a **ROS 2 / Gazebo simulation**, a **MATLAB / Simulink simulation** (bonus) and the **real robot**.

**Full report:** [MCT443s_Project_Report.pdf](docs/MCT443s_Project_Report.pdf)

**Videos of the simulation and the real robot:** [Google Drive folder](https://drive.google.com/drive/folders/12F8nLVS-emdOBy8VlAP8v4UcVBuxvNi1?usp=drive_link)

## Folders

```
MCT443s_AMR/
├── ros2_ws/src/            ROS 2 packages
│   ├── amr_description/    robot model (URDF, meshes, wheel controllers)
│   ├── amr_gazebo/         simulation worlds, sensor bridge, sim.launch.py
│   ├── amr_interfaces/     our two messages: LaneInfo and ObstacleInfo
│   ├── amr_perception/     lane detector (camera) and obstacle detector (ultrasonic)
│   ├── amr_control/        lane follower, mission, EKF settings, all task launch files
│   └── amr_hardware/       real robot only: ESP32 bridge, ultrasonic driver, camera
├── matlab/                 MATLAB scripts and Simulink model (bonus)
├── esp32/                  ESP32 program: wheel PID, encoders, gyro (micro-ROS)
├── calibration/            camera calibration of the real robot
├── control_window/         window on the laptop: start, stop and watch the real robot
└── docs/                   project report (PDF) and pictures for this page
```

## 1. Run the simulation (ROS 2 + Gazebo)

**You need:** Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (desktop) and `ros-dev-tools`.

**Download and build (one time):**

```bash
git clone https://github.com/mohammedhisham371-arch/AMR_team_5.git MCT443s_AMR
cd MCT443s_AMR/ros2_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init          # only if you never did it before
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

**In every new terminal, inside `ros2_ws`:**

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

**Task 1 – stay in the lane:**

```bash
ros2 launch amr_control task1.launch.py
```

The robot starts 8 cm away from the lane centre and turned by 10°, to show that it steers back. To start in the centre:

```bash
ros2 launch amr_control task1.launch.py start_y:=0 start_yaw_deg:=0
```

**Task 2 – go around two boxes:**

```bash
ros2 launch amr_control task2.launch.py
```

The nodes start 8 seconds after Gazebo. Then the robot drives, and the terminal shows `FINISHED!` at the end. Press `Ctrl+C` to close everything. Add `debug_view:=false` to hide the dashboard window.

![Dashboard in the simulation](docs/images/gazebo_dashboard.jpg)

**Settings:** all numbers (speed, steering, lane width, box distance) are in `ros2_ws/src/amr_control/config/`. Run `colcon build` again after a change.

## 2. Run the MATLAB / Simulink model (bonus)

Only base MATLAB and base Simulink are needed. No extra toolbox.

1. Open MATLAB and go to the folder `matlab`.
2. Run:

```matlab
run_all_tasks
```

This runs Task 1, Task 2 and the Simulink check, and it draws the plots. The Simulink model is `AMR_Navigation_Sim.slx`. The robot sizes are read from the same `amr.urdf.xacro` that Gazebo uses.

![Simulink model](docs/images/simulink_model.png)

## 3. Run the real robot

**Parts:** Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy), ESP32, 2 DC motors with encoders, BTS7960 drivers, MPU-6050, USB camera, HC-SR04.

> **Safety:** one person must always stand near the red emergency stop. The HC-SR04 must have **3.3 V**. With 5 V its ECHO wire can break the Raspberry Pi.

**Prepare (one time):**

1. **ESP32:** open `esp32/amr_esp32_base/amr_esp32_base.ino` in the Arduino IDE. Install the [micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino) library (Jazzy) and upload.
2. **Raspberry Pi, programs:** copy all packages except `amr_gazebo` to `~/amr_ws/src` and build:

```bash
sudo apt install -y ros-dev-tools ros-jazzy-robot-localization ros-jazzy-cv-bridge ros-jazzy-v4l2-camera ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-tf2-ros python3-gpiozero python3-lgpio
cd ~/amr_ws && source /opt/ros/jazzy/setup.bash && colcon build
```

3. **Raspberry Pi, micro-ROS agent:** build it in `~/uros_ws` with [micro_ros_setup](https://github.com/micro-ROS/micro_ros_setup) (branch `jazzy`).
4. **Raspberry Pi, camera calibration:**

```bash
mkdir -p ~/.ros/camera_info
cp calibration/webcamera_calibration.yaml ~/.ros/camera_info/webcamera:_webcamera.yaml
```

This file is only for our camera. Another camera needs its own calibration.

**Drive (on the Raspberry Pi):**

```bash
source /opt/ros/jazzy/setup.bash
source ~/uros_ws/install/setup.bash
source ~/amr_ws/install/setup.bash
ros2 launch amr_control real_task1.launch.py     # Task 1
ros2 launch amr_control real_task2.launch.py     # Task 2
```

Do not touch the robot in the first 10 seconds, because the ESP32 measures the gyro error in this time.

**Or use the control window on the laptop:**

```bash
sudo apt install -y python3-paramiko
python3 control_window/amr_gui/amr_gui.py            # real robot
python3 control_window/amr_gui/amr_gui.py --demo     # practice, no robot needed
```

![Control window](docs/images/control_window.jpg)

The window has three looks. This is the Rock show look, before the start and during Task 2 (practice mode):

![Control window before the start](docs/images/control_window_ready.jpg)

![Control window during Task 2](docs/images/control_window_task2.jpg)

## How it works

| Node | Job | Sends |
|---|---|---|
| `lane_detector` | finds the two tapes in the camera picture | `/lane/info` |
| `obstacle_detector` | says if a box is near | `/obstacles/info` |
| `mission` | decides which lane | `/mission/target_lane` |
| `lane_follower` | steers the robot | `/diff_drive_controller/cmd_vel` |
| `ekf_filter_node` | mixes wheels and gyro (robot_localization) | `/odometry/filtered` |
| `base_bridge` (real robot) | connects the ESP32 to ROS 2 | `/diff_drive_controller/odom`, `/imu` |

The simulation and the real robot use the **same topic names**. So the same thinking nodes work in both.

## Results

| | Gazebo | MATLAB (bonus) | Real robot |
|---|---|---|---|
| Task 1 | 10.31 m in 25.2 s | 10 m in 12.82 s | whole track, lane kept |
| Task 2 | both lane changes, no box touched | both lane changes, no box touched | both lane changes, both boxes passed |

## Team

| Part | Name |
|---|---|
| Gazebo simulation, position of the robot (EKF) | Mohammed Hisham Zain Eldeen |
| MATLAB / Simulink | Mohamed Sayme Ahmed |
| Camera and lane | Ahmed Hatem Mahmoud |
| Driving and wheel control | Mariam Nabil, Yousef Kheriba |
| Obstacles, control window and tests | Ahmed Ayman Khalifa |

Supervisors: Dr. Diaa Emad, Eng. Hossam
