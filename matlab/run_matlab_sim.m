function [log, metrics] = run_matlab_sim(params)
% RUN_MATLAB_SIM Executes closed-loop AMR simulation for Task 1 or Task 2.
%
% Evaluates all MCT443s Section 7 metrics:
%   - Task completion & completion time
%   - Wheel tape-touch count & penalty (Section 7.2: 3 touches = 1 mark penalty)
%   - Obstacle collision check
%   - Cross-track error (RMS & Max) & Localization RMSE

    addpath(fullfile(fileparts(mfilename('fullpath')), 'modules'));
    rng(42); % Reproducible sensor noise

    dt = params.dt;
    N  = floor(params.t_max / dt) + 1;

    % Pre-allocate logs
    t_vec       = zeros(N, 1);
    true_states = zeros(N, 5);
    est_states  = zeros(N, 4);
    ref_log     = zeros(N, 4); % [y_ref, theta_ref, v_ref, fsm_state]
    cmd_log     = zeros(N, 2); % [v_cmd, steer_cmd]
    wheel_log   = zeros(N, 2); % [omega_R, omega_L]
    err_log     = zeros(N, 3); % [e_y, e_theta, e_v]
    obs_log     = zeros(N, 2); % [obs_detected, obs_dist]

    % Initial conditions
    true_state = [params.x0; params.y0; params.theta0; 0.0; 0.0];
    est_state  = [params.x0; params.y0; params.theta0; 0.0];

    fsm.state      = 0; % FOLLOW_RIGHT
    fsm.x_start    = params.x0;
    fsm.y_start    = params.y0;
    fsm.y_goal     = params.y_right_lane;
    fsm.last_y_ref = params.y_right_lane;

    ctrl.e_v_int  = 0.0;
    ctrl.e_v_prev = 0.0;
    ctrl.e_y_prev = 0.0;

    % Evaluation counters
    tape_touches   = 0;
    in_tape_touch  = false;
    collision_flag = false;
    finish_idx     = N;
    finished       = false;

    for k = 1:N
        t = (k - 1) * dt;
        t_vec(k) = t;

        % 1. Sensors
        meas = sensor_suite(true_state, params);

        % 2. Localization (Sensor Fusion)
        if k > 1
            est_state = state_estimator(est_state, meas, params);
        end

        % 3. Decision Making (Sensor-triggered FSM)
        [ref, fsm] = lane_decision_fsm(est_state, meas, fsm, params);

        % 4. Motion Control
        [u_cmd, ctrl, errs] = motion_controller(est_state, ref, ctrl, params);

        % 5. Vehicle Plant (Actuators + Kinematics)
        [true_state_next, wheel_speeds] = vehicle_kinematics(true_state, u_cmd, params);

        % Log step
        true_states(k, :) = true_state.';
        est_states(k, :)  = est_state.';
        ref_log(k, :)     = [ref.y_ref, ref.theta_ref, ref.v_ref, ref.state];
        cmd_log(k, :)     = u_cmd.';
        wheel_log(k, :)   = wheel_speeds.';
        err_log(k, :)     = [errs.e_y, errs.e_theta, errs.e_v];
        obs_log(k, :)     = [double(meas.obs_detected), meas.obs_dist];

        % --- Check Section 7.2: Wheel touching road boundary black tape ---
        % Outer boundaries: y = 0.0 and y = y_max_road (using actual wheel outer width)
        if isfield(params, 'outer_width')
            half_w = 0.5 * params.outer_width;
        else
            half_w = 0.5 * params.width;
        end
        y_low  = true_state(2) - half_w;
        y_high = true_state(2) + half_w;
        touching_outer = (y_low <= params.y_min_road) || (y_high >= params.y_max_road);

        % In Task 1, lane boundaries are outer boundaries.
        % In Task 2, center divider (y = 0.40) is only allowed to be crossed during switching (states 1 & 3).
        touching_center = false;
        if params.task_id == 2 && (ref.state == 0 || ref.state == 2)
            touching_center = (y_low < 0.40 && y_high > 0.40);
        end

        if (touching_outer || touching_center) && ~in_tape_touch
            tape_touches  = tape_touches + 1;
            in_tape_touch = true;
        elseif ~(touching_outer || touching_center)
            in_tape_touch = false;
        end

        % --- Check Obstacle Collision ---
        for j = 1:size(params.obstacles, 1)
            ox = params.obstacles(j, 1);
            oy = params.obstacles(j, 2);
            ol = params.obstacles(j, 3);
            ow = params.obstacles(j, 4);
            if abs(true_state(1) - ox) < 0.5 * (params.length + ol) && ...
               abs(true_state(2) - oy) < 0.5 * (params.width  + ow)
                collision_flag = true;
            end
        end

        true_state = true_state_next;

        % Stop shortly after crossing 10 m finish line
        if ~finished && true_state(1) >= params.road_length
            finished   = true;
            finish_idx = k;
            break;
        end
    end

    % Trim logs to actual finish index
    idx = 1:finish_idx;
    log.t           = t_vec(idx);
    log.true_states = true_states(idx, :);
    log.est_states  = est_states(idx, :);
    log.ref         = ref_log(idx, :);
    log.cmd         = cmd_log(idx, :);
    log.wheels      = wheel_log(idx, :);
    log.errors      = err_log(idx, :);
    log.obs         = obs_log(idx, :);
    log.params      = params;

    % Compute Performance Metrics (Section 7)
    metrics.task_id         = params.task_id;
    metrics.completed       = finished;
    metrics.completion_time = log.t(end);
    metrics.tape_touches    = tape_touches;
    metrics.tape_penalty    = floor(tape_touches / 3); % 3 touches = 1 mark penalty
    metrics.collision       = collision_flag;
    metrics.max_cte         = max(abs(log.ref(:,1) - log.true_states(:,2)));
    metrics.rms_cte         = sqrt(mean((log.ref(:,1) - log.true_states(:,2)).^2));
    metrics.loc_rmse_xy     = sqrt(mean(sum((log.true_states(:,1:2) - log.est_states(:,1:2)).^2, 2)));
end
