function params = robot_params(task_id, urdf_path)
% ROBOT_PARAMS Centralized configuration for MCT443s AMR MATLAB/Simulink Bonus.
%
% Usage:
%   params = robot_params(1);                      % Task 1 (uses amr.urdf.xacro)
%   params = robot_params(2);                      % Task 2 (uses amr.urdf.xacro)
%   params = robot_params(2, 'amr.urdf.xacro');    % Explicit URDF/Xacro path
%
% All physical dimensions are synchronized with amr.urdf.xacro and MCT443s PDF.

    if nargin < 1 || isempty(task_id)
        task_id = 2;
    end
    if nargin < 2
        default_urdf = fullfile(fileparts(mfilename('fullpath')), 'amr.urdf.xacro');
        if isfile(default_urdf)
            urdf_path = default_urdf;
        else
            urdf_path = '';
        end
    end

    %% 1. Simulation Settings
    params.task_id = task_id;       % 1 = Lane Following, 2 = Obstacle Avoidance
    params.dt      = 0.01;          % Simulation time step [s] (100 Hz)
    params.t_max   = 25.0;          % Max simulation time [s]

    %% 2. Vehicle Mechanical Parameters (Defaults overridden by amr.urdf.xacro)
    params.drive_type       = 'differential';
    params.width            = 0.314;  % Chassis width [m]
    params.length           = 0.497;  % Chassis length [m]
    params.chassis_height   = 0.220;  % Chassis height [m]
    params.wheel_radius     = 0.049;  % Wheel radius r [m]
    params.wheel_width      = 0.039;  % Wheel tire width [m]
    params.wheel_separation = 0.3426; % Track width W between left/right wheels [m]
    params.outer_width      = 0.3816; % Total width across outer wheel edges [m]
    params.caster_radius    = 0.020;  % Front/rear caster ball radius [m]
    params.wheelbase        = 0.350;  % Distance between casters [m]
    params.mass             = 10.33;  % Total robot mass [kg]

    % Actuator limits & first-order motor lag (v_max <= r * 20 rad/s = 0.98 m/s)
    params.v_max           = 0.98;        % Max linear speed [m/s]
    params.v_target        = 0.78;        % Target cruise speed [m/s]
    params.w_max           = 2.60;        % Max yaw rate [rad/s]
    params.delta_max       = deg2rad(32); % Max steering angle [rad] (if Ackermann)
    params.tau_v           = 0.08;        % Linear velocity actuator time constant [s]
    params.tau_w           = 0.06;        % Yaw rate actuator time constant [s]

    %% 3. Track & Task Geometry (Section 4.1 & 4.2)
    params.road_length = 10.0;  % Track length [m]
    params.lane_width  = 0.40;  % Single lane width [m]

    % Lane centers (y = 0 is the outer right black tape)
    params.y_right_lane = 0.20; % Center of Right Lane [m]
    params.y_left_lane  = 0.60; % Center of Left Lane [m]

    if task_id == 1
        params.num_lanes  = 1;
        params.y_min_road = 0.00;
        params.y_max_road = 0.40;
        % Start with small offset inside lane to demonstrate lane-keeping recovery
        params.x0     = 0.0;
        params.y0     = 0.22;         % 2 cm off center
        params.theta0 = deg2rad(-4);  % -4 deg initial heading error
        params.obstacles = zeros(0, 4);
    else
        params.num_lanes  = 2;
        params.y_min_road = 0.00;
        params.y_max_road = 0.80;
        % Start centered in right lane (Section 4.2)
        params.x0     = 0.0;
        params.y0     = 0.20;
        params.theta0 = 0.0;
        % Obstacles: [x_center, y_center, length_x, width_y]
        % Obstacle 1: Right lane at 4 m | Obstacle 2: Left lane at 8 m
        params.obstacles = [
            4.0, params.y_right_lane, 0.22, 0.20;
            8.0, params.y_left_lane,  0.22, 0.20
        ];
    end

    %% 4. Sensor Simulation Parameters (Section 3.3 & 5.2)
    params.sensor_noise_enabled = true;
    params.cam_y_noise_std      = 0.004;        % Camera lateral measurement noise [m]
    params.imu_yaw_noise_std    = deg2rad(0.35);% IMU yaw angle noise [rad]
    params.enc_v_noise_std      = 0.012;        % Wheel encoder velocity noise [m/s]

    % Ultrasonic / LiDAR obstacle detector
    params.obs_detect_range   = 1.80; % Trigger distance to start lane switch [m]
    params.obs_fov_half_angle = deg2rad(22);
    params.obs_lateral_margin = 0.16;

    %% 5. State Estimation / Sensor Fusion (Section 5.4)
    params.alpha_imu = 0.85;
    params.alpha_cam = 0.72;

    %% 6. Motion Control & Lane-Switch Planner (Section 5.5)
    % Speed PID controller
    params.Kp_v = 2.5;
    params.Ki_v = 1.2;
    params.Kd_v = 0.05;

    % Lateral & Heading controller (tuned for precise tracking with 34.26 cm track)
    params.k_stanley = 3.8;
    params.k_heading = 3.2;
    params.k_lat_d   = 0.40;
    params.k_soft    = 0.15;

    % Smooth lane-change trajectory length along x [m]
    params.lane_switch_dist = 1.45;

    %% 7. Override Vehicle Dimensions from URDF/Xacro
    if ~isempty(urdf_path) && isfile(urdf_path)
        params = load_urdf_params(urdf_path, params);
    end
end
