function [u_cmd, ctrl_next, errors] = motion_controller(est_pose, ref, ctrl_prev, params)
% MOTION_CONTROLLER Speed PID + Lateral/Heading Stanley-PID Controller.
%
% Inputs:
%   est_pose  = [x_est; y_est; theta_est; v_est]
%   ref       = struct(.y_ref, .theta_ref, .v_ref, .state)
%   ctrl_prev = struct(.e_v_int, .e_v_prev, .e_y_prev)
%   params    = struct from robot_params()
%
% Outputs:
%   u_cmd     = [v_cmd; steer_cmd]
%   ctrl_next = updated controller memory
%   errors    = struct(.e_y, .e_theta, .e_v)

    dt = params.dt;
    y_est     = est_pose(2);
    theta_est = est_pose(3);
    v_est     = est_pose(4);

    %% 1. Longitudinal Speed PID Controller (with anti-windup)
    e_v     = ref.v_ref - v_est;
    e_v_int = max(-1.0, min(1.0, ctrl_prev.e_v_int + e_v * dt));
    e_v_der = (e_v - ctrl_prev.e_v_prev) / dt;

    v_cmd = ref.v_ref + params.Kp_v * e_v + params.Ki_v * e_v_int + params.Kd_v * e_v_der;
    v_cmd = max(0.0, min(params.v_max, v_cmd));

    if ref.state == 4 % Finished
        v_cmd = 0.0;
    end

    %% 2. Lateral & Heading Controller (Stanley + Derivative Damping)
    e_y     = ref.y_ref - y_est;
    e_theta = atan2(sin(ref.theta_ref - theta_est), cos(ref.theta_ref - theta_est));
    e_y_der = (e_y - ctrl_prev.e_y_prev) / dt;

    % Heading stabilization + Cross-track correction
    v_eff = max(v_est, 0.25);

    if strcmpi(params.drive_type, 'ackermann')
        % Stanley steering law for Kinematic Bicycle Model
        delta_cmd = params.k_heading * e_theta ...
                  + atan2(params.k_stanley * e_y, v_eff + params.k_soft) ...
                  + params.k_lat_d * e_y_der;
        steer_cmd = max(-params.delta_max, min(params.delta_max, delta_cmd));
    else
        % Differential-drive yaw-rate control law
        w_cmd = params.k_heading * e_theta ...
              + params.k_stanley * atan2(e_y, 0.35) ...
              + params.k_lat_d * e_y_der;
        steer_cmd = max(-params.w_max, min(params.w_max, w_cmd));
    end

    if ref.state == 4
        steer_cmd = 0.0;
    end

    u_cmd = [v_cmd; steer_cmd];

    ctrl_next.e_v_int  = e_v_int;
    ctrl_next.e_v_prev = e_v;
    ctrl_next.e_y_prev = e_y;

    errors.e_y     = e_y;
    errors.e_theta = e_theta;
    errors.e_v     = e_v;
end
