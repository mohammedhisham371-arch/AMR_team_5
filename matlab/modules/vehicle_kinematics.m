function [state_next, wheel_speeds] = vehicle_kinematics(state, u_cmd, params)
% VEHICLE_KINEMATICS Updates AMR pose and velocities (Differential or Ackermann).
%
% Inputs:
%   state  = [x; y; theta; v; w_or_delta]
%   u_cmd  = [v_cmd; steer_cmd]  (steer_cmd = w_cmd for diff, delta_cmd for ackermann)
%   params = struct from robot_params()
%
% Outputs:
%   state_next   = updated state vector at t + dt
%   wheel_speeds = [omega_R; omega_L] rear wheel angular velocities [rad/s]

    dt = params.dt;
    x     = state(1);
    y     = state(2);
    theta = state(3);
    v     = state(4);
    u_lat = state(5); % yaw rate w (differential) or steering angle delta (ackermann)

    % 1. Clamp actuator commands to physical limits
    v_cmd = max(0.0, min(params.v_max, u_cmd(1)));
    if strcmpi(params.drive_type, 'ackermann')
        lat_cmd = max(-params.delta_max, min(params.delta_max, u_cmd(2)));
    else
        lat_cmd = max(-params.w_max, min(params.w_max, u_cmd(2)));
    end

    % 2. First-order actuator / motor lag dynamics
    v_next     = v     + (dt / params.tau_v) * (v_cmd   - v);
    u_lat_next = u_lat + (dt / params.tau_w) * (lat_cmd - u_lat);

    % 3. Compute yaw rate omega from drive kinematics
    if strcmpi(params.drive_type, 'ackermann')
        % Kinematic Bicycle Model
        omega = (v_next / params.wheelbase) * tan(u_lat_next);
    else
        % Differential Drive Model
        omega = u_lat_next;
    end

    % 4. Midpoint (RK2) integration of vehicle pose
    theta_mid = theta + 0.5 * omega * dt;
    x_next     = x + v_next * cos(theta_mid) * dt;
    y_next     = y + v_next * sin(theta_mid) * dt;
    theta_next = atan2(sin(theta + omega * dt), cos(theta + omega * dt));

    state_next = [x_next; y_next; theta_next; v_next; u_lat_next];

    % 5. Equivalent rear wheel angular speeds [rad/s]
    r = params.wheel_radius;
    W = params.wheel_separation;
    omega_R = (v_next + 0.5 * W * omega) / r;
    omega_L = (v_next - 0.5 * W * omega) / r;
    wheel_speeds = [omega_R; omega_L];
end
