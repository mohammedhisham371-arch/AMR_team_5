function [ref, fsm_next] = lane_decision_fsm(est_pose, meas, fsm_prev, params)
% LANE_DECISION_FSM Sensor-triggered Finite State Machine for Task 1 & Task 2.
%
% States:
%   0 = FOLLOW_RIGHT    : Track right lane center (y = 0.20 m)
%   1 = SWITCH_TO_LEFT  : Smooth cosine S-curve transition to left lane (y = 0.60 m)
%   2 = FOLLOW_LEFT     : Track left lane center (y = 0.60 m)
%   3 = SWITCH_TO_RIGHT : Smooth cosine S-curve transition back to right lane (y = 0.20 m)
%   4 = FINISHED        : Reached 10 m track finish line, stop vehicle
%
% IMPORTANT (Section 4.2 & Section 8):
%   Lane switches are triggered strictly by the obstacle sensor (meas.obs_detected),
%   NOT by hardcoded obstacle coordinates.

    x_est = est_pose(1);
    y_est = est_pose(2);

    fsm_next = fsm_prev;
    state    = fsm_prev.state;

    % Check finish line first
    if x_est >= params.road_length
        state = 4;
    end

    switch state
        case 0 % FOLLOW_RIGHT
            y_ref     = params.y_right_lane;
            theta_ref = 0.0;
            v_ref     = params.v_target;

            % Sensor-triggered avoidance in Task 2
            if params.task_id == 2 && meas.obs_detected
                state            = 1;
                fsm_next.x_start = x_est;
                fsm_next.y_start = y_est;
                fsm_next.y_goal  = params.y_left_lane;
            end

        case 1 % SWITCH_TO_LEFT (smooth cosine S-curve)
            L_sw = params.lane_switch_dist;
            s = (x_est - fsm_prev.x_start) / L_sw;
            if s >= 1.0
                s = 1.0;
                state = 2;
            elseif s < 0.0
                s = 0.0;
            end
            dy_total  = fsm_prev.y_goal - fsm_prev.y_start;
            y_ref     = fsm_prev.y_start + dy_total * 0.5 * (1 - cos(pi * s));
            dydx      = dy_total * 0.5 * (pi / L_sw) * sin(pi * s);
            theta_ref = atan(dydx);
            v_ref     = 0.85 * params.v_target; % Slight slowdown during lane switch

        case 2 % FOLLOW_LEFT
            y_ref     = params.y_left_lane;
            theta_ref = 0.0;
            v_ref     = params.v_target;

            % Sensor-triggered return to right lane when Obstacle 2 is detected
            if params.task_id == 2 && meas.obs_detected
                state            = 3;
                fsm_next.x_start = x_est;
                fsm_next.y_start = y_est;
                fsm_next.y_goal  = params.y_right_lane;
            end

        case 3 % SWITCH_TO_RIGHT (smooth cosine S-curve)
            L_sw = params.lane_switch_dist;
            s = (x_est - fsm_prev.x_start) / L_sw;
            if s >= 1.0
                s = 1.0;
                state = 0;
            elseif s < 0.0
                s = 0.0;
            end
            dy_total  = fsm_prev.y_goal - fsm_prev.y_start;
            y_ref     = fsm_prev.y_start + dy_total * 0.5 * (1 - cos(pi * s));
            dydx      = dy_total * 0.5 * (pi / L_sw) * sin(pi * s);
            theta_ref = atan(dydx);
            v_ref     = 0.85 * params.v_target;

        otherwise % 4 = FINISHED
            y_ref     = fsm_prev.last_y_ref;
            theta_ref = 0.0;
            v_ref     = 0.0;
    end

    fsm_next.state      = state;
    fsm_next.last_y_ref = y_ref;

    ref.y_ref     = y_ref;
    ref.theta_ref = theta_ref;
    ref.v_ref     = v_ref;
    ref.state     = state;
end
