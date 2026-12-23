function animate_amr(log, out_path, show_window)
% ANIMATE_AMR Plays a 2D top-down animation of the AMR and exports .mp4 or .gif.
%
% Usage:
%   animate_amr(log)                                 % Interactive playback
%   animate_amr(log, 'results/Task2.mp4', false)     % Export MP4 video
%   animate_amr(log, 'results/Task2.gif', false)     % Export GIF

    if nargin < 2, out_path = ''; end
    if nargin < 3, show_window = true; end

    p = log.params;
    vis_mode = 'on';
    if ~show_window, vis_mode = 'off'; end

    fig = figure('Color', 'w', 'Position', [100, 150, 1200, 440], 'Visible', vis_mode);
    ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');

    % Draw road & black electrical tape boundaries
    rectangle(ax, 'Position', [0, p.y_min_road, p.road_length, p.y_max_road - p.y_min_road], ...
        'FaceColor', [0.95 0.95 0.95], 'EdgeColor', 'none');
    plot(ax, [0 p.road_length], [p.y_min_road p.y_min_road], 'k-', 'LineWidth', 3.5);
    plot(ax, [0 p.road_length], [p.y_max_road p.y_max_road], 'k-', 'LineWidth', 3.5);
    if p.num_lanes == 2
        plot(ax, [0 p.road_length], [0.40 0.40], 'k--', 'LineWidth', 2.0);
    end

    % Draw obstacles
    for k = 1:size(p.obstacles, 1)
        ox = p.obstacles(k,1); oy = p.obstacles(k,2);
        ol = p.obstacles(k,3); ow = p.obstacles(k,4);
        rectangle(ax, 'Position', [ox - ol/2, oy - ow/2, ol, ow], ...
            'FaceColor', [0.85 0.25 0.2], 'EdgeColor', 'k', 'LineWidth', 1.5);
        text(ax, ox, oy + ow/2 + 0.06, sprintf('Obs %d', k), ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'Color', [0.75 0.1 0.1]);
    end

    % Animated graphics handles
    h_ref    = plot(ax, log.true_states(:,1), log.ref(:,1), 'g--', 'LineWidth', 1.2);
    h_trail  = plot(ax, nan, nan, 'b-', 'LineWidth', 2.0);
    h_sensor = patch(ax, nan, nan, [0.2 0.85 0.3], 'FaceAlpha', 0.20, 'EdgeColor', 'none');
    h_body   = patch(ax, nan, nan, [0.15 0.45 0.85], 'EdgeColor', 'k', 'LineWidth', 1.5);
    h_head   = plot(ax, nan, nan, 'y-', 'LineWidth', 2.4);
    h_hud    = title(ax, '', 'FontWeight', 'bold', 'FontSize', 11);

    xlim(ax, [-0.3, p.road_length + 0.3]);
    ylim(ax, [p.y_min_road - 0.25, p.y_max_road + 0.28]);
    xlabel(ax, 'Longitudinal Position x [m]'); ylabel(ax, 'Lateral Position y [m]');
    legend(ax, [h_ref, h_trail, h_body], {'Reference Path', 'Robot Trajectory', 'AMR Chassis'}, ...
        'Location', 'northeastoutside');

    % Setup video/gif writer if requested
    is_mp4 = ~isempty(out_path) && endsWith(lower(out_path), '.mp4');
    is_gif = ~isempty(out_path) && endsWith(lower(out_path), '.gif');
    if is_mp4
        vw = VideoWriter(out_path, 'MPEG-4');
        vw.FrameRate = 20;
        vw.Quality   = 95;
        open(vw);
    end

    state_names = {'FOLLOW RIGHT', 'SWITCH -> LEFT', 'FOLLOW LEFT', 'SWITCH -> RIGHT', 'FINISHED'};
    step_stride = 5; % 20 FPS real-time playback (dt=0.01 -> 0.05s per frame)
    L = p.length; W = p.width;

    body_local = [-L/2,  L/2,  L/2, -L/2;
                  -W/2, -W/2,  W/2,  W/2];

    first_frame = true;
    for k = 1:step_stride:length(log.t)
        xk  = log.true_states(k, 1);
        yk  = log.true_states(k, 2);
        thk = log.true_states(k, 3);
        vk  = log.true_states(k, 4);
        stk = round(log.ref(k, 4)) + 1;
        stk = max(1, min(5, stk));

        R = [cos(thk), -sin(thk); sin(thk), cos(thk)];
        body_world = R * body_local + [xk; yk];
        set(h_body, 'XData', body_world(1,:), 'YData', body_world(2,:));

        % Heading arrow on chassis
        front_pt = R * [L/2; 0] + [xk; yk];
        set(h_head, 'XData', [xk, front_pt(1)], 'YData', [yk, front_pt(2)]);

        % Forward ultrasonic/LiDAR cone
        cone_r = p.obs_detect_range;
        ang    = p.obs_fov_half_angle;
        cone_local = [L/2, L/2 + cone_r*cos(ang), L/2 + cone_r*cos(-ang);
                      0,   cone_r*sin(ang),       cone_r*sin(-ang)];
        cone_world = R * cone_local + [xk; yk];
        set(h_sensor, 'XData', cone_world(1,:), 'YData', cone_world(2,:));
        if log.obs(k, 1) > 0.5
            set(h_sensor, 'FaceColor', [1.0 0.2 0.2], 'FaceAlpha', 0.35);
        else
            set(h_sensor, 'FaceColor', [0.2 0.85 0.3], 'FaceAlpha', 0.18);
        end

        set(h_trail, 'XData', log.true_states(1:k, 1), 'YData', log.true_states(1:k, 2));
        set(h_hud, 'String', sprintf('MCT443s AMR | Task %d | t = %.2fs | v = %.2f m/s | State: %s | Obs Detected: %d', ...
            p.task_id, log.t(k), vk, state_names{stk}, log.obs(k,1)));

        drawnow;

        if is_mp4
            writeVideo(vw, getframe(fig));
        elseif is_gif
            frame = getframe(fig);
            [imind, cm] = rgb2ind(frame2im(frame), 256);
            if first_frame
                imwrite(imind, cm, out_path, 'gif', 'Loopcount', inf, 'DelayTime', 0.05);
                first_frame = false;
            else
                imwrite(imind, cm, out_path, 'gif', 'WriteMode', 'append', 'DelayTime', 0.05);
            end
        end
    end

    if is_mp4
        close(vw);
    end
    if ~show_window
        close(fig);
    end
end
