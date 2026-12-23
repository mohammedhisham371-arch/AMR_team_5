function meas = sensor_suite(true_state, params)
% SENSOR_SUITE Simulates Camera, IMU, Wheel Encoders, and Ultrasonic/LiDAR.
%
% Inputs:
%   true_state = [x; y; theta; v; u_lat]
%   params     = struct from robot_params()
%
% Output struct meas:
%   .y_cam        - Camera-estimated lateral position [m]
%   .theta_imu    - IMU yaw angle [rad]
%   .v_enc        - Encoder linear speed [m/s]
%   .w_enc        - Encoder yaw rate [rad/s]
%   .obs_detected - Boolean flag (true if obstacle is within trigger range ahead)
%   .obs_dist     - Distance to nearest obstacle in front [m] (Inf if none)

    x     = true_state(1);
    y     = true_state(2);
    theta = true_state(3);
    v     = true_state(4);

    if strcmpi(params.drive_type, 'ackermann')
        w_true = (v / params.wheelbase) * tan(true_state(5));
    else
        w_true = true_state(5);
    end

    % 1. Add realistic Gaussian sensor noise if enabled
    if params.sensor_noise_enabled
        n_cam = params.cam_y_noise_std   * randn();
        n_imu = params.imu_yaw_noise_std * randn();
        n_v   = params.enc_v_noise_std   * randn();
        n_w   = (params.enc_v_noise_std / params.wheel_separation) * randn();
    else
        n_cam = 0; n_imu = 0; n_v = 0; n_w = 0;
    end

    meas.y_cam     = y + n_cam;
    meas.theta_imu = atan2(sin(theta + n_imu), cos(theta + n_imu));
    meas.v_enc     = max(0, v + n_v);
    meas.w_enc     = w_true + n_w;

    % 2. Ultrasonic / LiDAR forward obstacle detection
    % Checks obstacles in robot body frame (front of robot)
    meas.obs_detected = false;
    meas.obs_dist     = inf;

    ct = cos(theta);
    st = sin(theta);
    n_obs = size(params.obstacles, 1);

    for k = 1:n_obs
        ox = params.obstacles(k, 1);
        oy = params.obstacles(k, 2);
        ol = params.obstacles(k, 3);
        ow = params.obstacles(k, 4);

        % Relative vector in robot body frame
        dx_world = ox - x;
        dy_world = oy - y;
        dx_body  =  ct * dx_world + st * dy_world;
        dy_body  = -st * dx_world + ct * dy_world;

        % Surface-to-surface longitudinal distance
        dist_front = dx_body - 0.5 * ol - 0.5 * params.length;

        % Check if obstacle is ahead and inside the forward lane corridor / FoV
        lateral_thresh = params.obs_lateral_margin + 0.5 * ow;
        bearing = abs(atan2(dy_body, max(dx_body, 1e-3)));

        if dist_front > 0 && dist_front <= params.obs_detect_range && ...
           abs(dy_body) <= lateral_thresh && bearing <= params.obs_fov_half_angle
            meas.obs_detected = true;
            if dist_front < meas.obs_dist
                meas.obs_dist = dist_front;
            end
        end
    end
end
