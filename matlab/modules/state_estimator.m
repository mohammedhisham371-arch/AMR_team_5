function est_next = state_estimator(est_prev, meas, params)
% STATE_ESTIMATOR Sensor Fusion Localization (Wheel Odometry + IMU + Camera).
%
% Implements a lightweight Complementary Filter fusing:
%   - Wheel encoder dead-reckoning (x, y, theta)
%   - IMU yaw angle measurement
%   - Camera lateral lane-offset measurement
%
% Inputs:
%   est_prev = [x_est; y_est; theta_est; v_est]
%   meas     = sensor struct from sensor_suite()
%   params   = struct from robot_params()
%
% Output:
%   est_next = [x_est; y_est; theta_est; v_est]

    dt = params.dt;
    x_p     = est_prev(1);
    y_p     = est_prev(2);
    theta_p = est_prev(3);

    % 1. Odometry prediction step
    theta_odom = theta_p + meas.w_enc * dt;
    theta_odom = atan2(sin(theta_odom), cos(theta_odom));

    % Fuse odometry yaw with IMU yaw (shortest angular difference)
    yaw_diff  = atan2(sin(meas.theta_imu - theta_odom), cos(meas.theta_imu - theta_odom));
    theta_est = theta_odom + params.alpha_imu * yaw_diff;
    theta_est = atan2(sin(theta_est), cos(theta_est));

    % Predict position using fused heading and encoder velocity
    x_pred = x_p + meas.v_enc * cos(theta_est) * dt;
    y_pred = y_p + meas.v_enc * sin(theta_est) * dt;

    % 2. Fuse lateral position with camera lane measurement
    y_est = (1 - params.alpha_cam) * y_pred + params.alpha_cam * meas.y_cam;

    est_next = [x_pred; y_est; theta_est; meas.v_enc];
end
