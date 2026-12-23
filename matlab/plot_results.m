function plot_results(log, metrics, save_path)
% PLOT_RESULTS Generates publication-quality figures for the Technical Report.
%
% Plots:
%   1. Top-down 2D trajectory (black electrical tape boundaries, obstacles, true vs est)
%   2. Cross-Track Error (e_y) vs. Time
%   3. Heading Angle (theta) & Reference Heading vs. Time
%   4. Linear Velocity & Steering / Yaw Rate Control Effort vs. Time

    p = log.params;
    t = log.t;
    x = log.true_states(:, 1);
    y = log.true_states(:, 2);
    theta = log.true_states(:, 3);
    v = log.true_states(:, 4);
    u_lat = log.true_states(:, 5);

    x_est = log.est_states(:, 1);
    y_est = log.est_states(:, 2);
    y_ref = log.ref(:, 1);
    theta_ref = log.ref(:, 2);

    fig = figure('Color', 'w', 'Position', [80, 60, 1200, 820], 'Visible', 'off');
    tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    task_title = sprintf('MCT443s AMR Simulation - Task %d (%s Drive) | Time: %.2fs | Tape Touches: %d | Collision: %s', ...
        p.task_id, p.drive_type, metrics.completion_time, metrics.tape_touches, string(metrics.collision));
    title(tl, task_title, 'FontWeight', 'bold', 'FontSize', 12);

    %% Subplot 1 (Top Full Width): 2D Road Trajectory
    nexttile([1, 2]); hold on; grid on;
    % Road background
    rectangle('Position', [0, p.y_min_road, p.road_length, p.y_max_road - p.y_min_road], ...
        'FaceColor', [0.95 0.95 0.95], 'EdgeColor', 'none');
    % Black electrical tape lane boundaries
    plot([0 p.road_length], [p.y_min_road p.y_min_road], 'k-', 'LineWidth', 3.0, 'DisplayName', 'Lane Tape Boundary');
    plot([0 p.road_length], [p.y_max_road p.y_max_road], 'k-', 'LineWidth', 3.0, 'HandleVisibility', 'off');
    if p.num_lanes == 2
        plot([0 p.road_length], [0.40 0.40], 'k--', 'LineWidth', 2.0, 'DisplayName', 'Center Lane Divider');
    end
    % Obstacles
    for k = 1:size(p.obstacles, 1)
        ox = p.obstacles(k,1); oy = p.obstacles(k,2);
        ol = p.obstacles(k,3); ow = p.obstacles(k,4);
        rectangle('Position', [ox - ol/2, oy - ow/2, ol, ow], ...
            'FaceColor', [0.85 0.25 0.2], 'EdgeColor', 'k', 'LineWidth', 1.2);
        text(ox, oy + ow/2 + 0.05, sprintf('Obs %d', k), ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'Color', [0.7 0.1 0.1]);
    end
    % Trajectories
    plot(x, y_ref, 'g--', 'LineWidth', 1.6, 'DisplayName', 'Reference Path');
    plot(x, y, 'b-', 'LineWidth', 2.2, 'DisplayName', 'True Robot Path');
    plot(x_est, y_est, 'm:', 'LineWidth', 1.5, 'DisplayName', 'Fused Estimate (Odom+IMU+Cam)');

    xlim([-0.2, p.road_length + 0.2]);
    ylim([p.y_min_road - 0.12, p.y_max_road + 0.16]);
    xlabel('Longitudinal Position x [m]');
    ylabel('Lateral Position y [m]');
    title('2D Track Trajectory & Obstacle Avoidance');
    legend('Location', 'northeastoutside');

    %% Subplot 2: Cross-Track Error
    nexttile; hold on; grid on;
    cte = (y_ref - y) * 100; % cm
    plot(t, cte, 'b-', 'LineWidth', 1.6);
    yline(0, 'k--');
    xlabel('Time [s]');
    ylabel('Cross-Track Error [cm]');
    title(sprintf('Lateral Tracking Error (RMS = %.2f cm, Max = %.2f cm)', ...
        metrics.rms_cte*100, metrics.max_cte*100));

    %% Subplot 3: Heading Stabilization
    nexttile; hold on; grid on;
    plot(t, rad2deg(theta_ref), 'g--', 'LineWidth', 1.5, 'DisplayName', 'Reference \theta');
    plot(t, rad2deg(theta), 'b-', 'LineWidth', 1.6, 'DisplayName', 'Actual \theta');
    xlabel('Time [s]');
    ylabel('Heading Angle [deg]');
    title('Heading Angle Stabilization');
    legend('Location', 'best');

    %% Subplot 4: Linear Velocity
    nexttile; hold on; grid on;
    plot(t, log.ref(:,3), 'g--', 'LineWidth', 1.5, 'DisplayName', 'Target Speed');
    plot(t, v, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Actual Speed');
    xlabel('Time [s]');
    ylabel('Velocity [m/s]');
    title('Longitudinal Speed Control');
    legend('Location', 'best');

    %% Subplot 5: Steering / Yaw Rate Command & Response
    nexttile; hold on; grid on;
    if strcmpi(p.drive_type, 'ackermann')
        plot(t, rad2deg(log.cmd(:,2)), 'r--', 'LineWidth', 1.3, 'DisplayName', 'Command \delta');
        plot(t, rad2deg(u_lat), 'b-', 'LineWidth', 1.6, 'DisplayName', 'Actual \delta');
        ylabel('Steering Angle [deg]');
        title('Servo Steering Control Effort');
    else
        plot(t, log.cmd(:,2), 'r--', 'LineWidth', 1.3, 'DisplayName', 'Command \omega');
        plot(t, u_lat, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Actual \omega');
        ylabel('Yaw Rate [rad/s]');
        title('Differential Drive Yaw Rate Control');
    end
    xlabel('Time [s]');
    legend('Location', 'best');

    if nargin >= 3 && ~isempty(save_path)
        exportgraphics(fig, save_path, 'Resolution', 200);
    end
    close(fig);
end
