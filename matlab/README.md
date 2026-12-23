# MCT443s Autonomous Mobile Robot (AMR) — MATLAB/Simulink Bonus

Complete mathematical modeling, sensor simulation, state estimation (sensor fusion), sensor-triggered obstacle avoidance FSM, and motion control simulation for **MCT443s Design of Autonomous Systems** (Section 5.7 Optional Bonus).

> **Zero extra toolboxes required** — uses only base MATLAB and base Simulink.

---

## Folder Structure

```text
MCT443s_AMR_MATLAB/
├── robot_params.m            % Centralized vehicle, track, sensor, and controller parameters
├── load_urdf_params.m        % Automatic URDF XML parser to sync dimensions from CAD
├── run_all_tasks.m           % One-click master script (runs Task 1, Task 2, Simulink & plots)
├── run_matlab_sim.m          % Closed-loop MATLAB simulation + Section 7 performance evaluator
├── build_simulink_model.m    % Programmatically builds AMR_Navigation_Sim.slx
├── AMR_Navigation_Sim.slx    % Generated Simulink closed-loop model
├── plot_results.m            % Report-ready plots (trajectory, CTE, heading, speed, steering)
├── animate_amr.m             % 2D top-down animation & GIF exporter for Project Video
├── modules/
│   ├── vehicle_kinematics.m  % Differential Drive & Ackermann (Bicycle) kinematics + motor lag
│   ├── sensor_suite.m        % Camera, IMU, Wheel Encoders, and Ultrasonic/LiDAR simulation
│   ├── state_estimator.m     % Complementary Filter sensor fusion (Odometry + IMU + Camera)
│   ├── lane_decision_fsm.m   % Sensor-triggered FSM with smooth cosine S-curve lane switches
│   └── motion_controller.m   % Speed PID + Stanley/Heading lateral stabilization
└── results/                  % Auto-generated PNG figures & optional GIF animation
```

---

## How to Run

1. Open MATLAB and set the Current Folder to `MCT443s_AMR_MATLAB/`.
2. Run the master script:
   ```matlab
   run_all_tasks
   ```
   This will:
   - Run **Task 1 (Lane Following)** and **Task 2 (Obstacle Avoidance with Lane Switching)**.
   - Print Section 7 evaluation metrics (Completion Time, Cross-Track Error, Tape Touches, Collisions, Localization RMSE).
   - Verify `AMR_Navigation_Sim.slx` in Simulink.
   - Save report figures in `results/`.
3. To view the interactive **2D Animation** (or export a GIF for the Project Video), open `run_all_tasks.m` and set:
   ```matlab
   SHOW_ANIMATION = true;
   EXPORT_GIF     = true;
   ```
4. To inspect and run the **Simulink block diagram** directly:
   ```matlab
   sim_params = robot_params(2);
   open_system('AMR_Navigation_Sim.slx');
   ```

---

## Plugging in Your CAD URDF (When Ready)

1. Copy your exported `robot.urdf` into `MCT443s_AMR_MATLAB/`.
2. In `run_all_tasks.m`, set:
   ```matlab
   URDF_FILE = 'robot.urdf';
   ```
3. `load_urdf_params.m` will automatically extract chassis length/width, wheel radius, wheel separation, wheelbase, total mass, and drive type (`differential` vs. `ackermann`).
