function animate_amr_3d(log, out_path, show_window, cam_mode)
% ANIMATE_AMR_3D Plays a 3D animation of the AMR (using real SolidWorks STL
% meshes from meshes/ if available) and optionally exports .mp4.
%
% Usage:
%   animate_amr_3d(log)                                           % Interactive 3D Chase Cam
%   animate_amr_3d(log, 'results/Task2_3D.mp4', false)            % Export 3D MP4 (Chase Cam)
%   animate_amr_3d(log, 'results/Task2_3D.mp4', false, 'overview')% Export 3D MP4 (Overview)

    if nargin < 2, out_path = ''; end
    if nargin < 3, show_window = true; end
    if nargin < 4 || isempty(cam_mode), cam_mode = 'chase'; end

    p = log.params;
    vis_mode = 'on';
    if ~show_window, vis_mode = 'off'; end

    fig = figure('Color', [0.96 0.97 0.99], 'Position', [80, 80, 1280, 720], 'Visible', vis_mode);
    ax = axes(fig);
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    set(ax, 'Projection', 'perspective', 'Color', [0.92 0.95 0.98]);
    lighting(ax, 'gouraud');
    camlight(ax, 'headlight');
    light(ax, 'Position', [5, -3, 6], 'Style', 'infinite');
    light(ax, 'Position', [5,  4, 4], 'Style', 'infinite');

    %% 1. Build 3D Road & Black Electrical Tape Lanes
    y0 = p.y_min_road;
    y1 = p.y_max_road;
    L_road = p.road_length;

    % Lab floor outside road
    patch(ax, [-1, L_road+1, L_road+1, -1], [y0-0.8, y0-0.8, y1+0.8, y1+0.8], [-0.004 -0.004 -0.004 -0.004], ...
        [0.84 0.86 0.88], 'EdgeColor', 'none');

    % Road lane surface
    patch(ax, [0, L_road, L_road, 0], [y0, y0, y1, y1], [0 0 0 0], ...
        [0.95 0.95 0.95], 'EdgeColor', 'none');

    % Black electrical tape boundaries (2 cm wide strips)
    tape_w = 0.02;
    draw_tape_strip(ax, 0, L_road, y0, tape_w, [0.08 0.08 0.08]);
    draw_tape_strip(ax, 0, L_road, y1, tape_w, [0.08 0.08 0.08]);
    if p.num_lanes == 2
        for xs = 0:0.45:(L_road - 0.25)
            draw_tape_strip(ax, xs, min(xs + 0.25, L_road), 0.40, tape_w, [0.12 0.12 0.12]);
        end
    end

    % Start (green) & Finish (red) strips
    patch(ax, [-0.04, 0.04, 0.04, -0.04], [y0, y0, y1, y1], [0.002 0.002 0.002 0.002], ...
        [0.15 0.75 0.3], 'EdgeColor', 'none');
    patch(ax, [L_road-0.04, L_road+0.04, L_road+0.04, L_road-0.04], [y0, y0, y1, y1], [0.002 0.002 0.002 0.002], ...
        [0.85 0.2 0.2], 'EdgeColor', 'none');

    %% 2. Build 3D Obstacles (Cardboard Boxes)
    obs_h = 0.26;
    for k = 1:size(p.obstacles, 1)
        ox = p.obstacles(k,1); oy = p.obstacles(k,2);
        ol = p.obstacles(k,3); ow = p.obstacles(k,4);
        draw_box_3d(ax, ox, oy, obs_h/2, ol, ow, obs_h, [0.78 0.56 0.34], [0.25 0.15 0.05]);
        text(ax, ox, oy, obs_h + 0.09, sprintf('Obstacle %d (%.0fm)', k, ox), ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 10, 'Color', [0.7 0.1 0.1]);
    end

    %% 3. Build 3D Robot Assembly (Real SolidWorks STL meshes from amr.urdf.xacro!)
    robot_tf = hgtransform('Parent', ax);
    L = p.length;
    W = p.width;
    r = p.wheel_radius;
    wy = p.wheel_separation / 2;

    mesh_dir   = fullfile(fileparts(mfilename('fullpath')), 'meshes');
    stl_base   = fullfile(mesh_dir, 'base_link.STL');
    stl_wheelL = fullfile(mesh_dir, 'wheel_1.STL');
    stl_wheelR = fullfile(mesh_dir, 'wheel_2.STL');

    use_stl = isfile(stl_base) && isfile(stl_wheelL) && isfile(stl_wheelR);
    has_wheel_spin = false;

    if use_stl
        fprintf('[3D] Loading SolidWorks STL meshes from %s ...\n', mesh_dir);

        % 3a. Chassis STL: base_footprint->base_link (z=r) + chassis_joint (z=0.02, rpy=[-pi/2, 0, pi/2])
        M_chassis = urdf_tf([0, 0, r + 0.02], [-pi/2, 0, pi/2]);
        add_stl_mesh(robot_tf, stl_base, M_chassis, [0.78 0.80 0.84], 0.30);

        % 3b. Left Wheel STL (spinning hgtransform at y = +wheel_separation/2, z = r)
        left_wheel_tf = hgtransform('Parent', robot_tf);
        set(left_wheel_tf, 'Matrix', makehgtform('translate', [0, wy, r]));
        M_wL_vis = urdf_tf([-0.00165, -0.34877, -0.00118], [-pi/2, -0.00532, pi]);
        add_stl_mesh(left_wheel_tf, stl_wheelL, M_wL_vis, [0.16 0.16 0.18], 0.25);

        % 3c. Right Wheel STL (spinning hgtransform at y = -wheel_separation/2, z = r)
        right_wheel_tf = hgtransform('Parent', robot_tf);
        set(right_wheel_tf, 'Matrix', makehgtform('translate', [0, -wy, r]));
        M_wR_vis = urdf_tf([-0.00165, -0.00617, -0.00118], [-pi/2, -0.00532, pi]);
        add_stl_mesh(right_wheel_tf, stl_wheelR, M_wR_vis, [0.16 0.16 0.18], 0.25);

        has_wheel_spin = true;
    else
        % Fallback procedural 3D robot if STL meshes are absent
        wheel_w = p.wheel_width;
        ch_h = p.chassis_height;
        ch_z = r + 0.02 + ch_h/2;
        draw_box_3d(robot_tf, 0, 0, ch_z, L, W, ch_h, [0.78 0.80 0.83], [0.25 0.28 0.32]);
        draw_wheel_3d(robot_tf, 0,  wy, r, r, wheel_w);
        draw_wheel_3d(robot_tf, 0, -wy, r, r, wheel_w);
    end

    % 3D Forward Sensor Detection Cone (attached to robot_tf)
    cone_r = p.obs_detect_range;
    ang    = p.obs_fov_half_angle;
    cx = [L/2, L/2 + cone_r*cos(ang), L/2 + cone_r*cos(-ang)];
    cy = [0,   cone_r*sin(ang),       cone_r*sin(-ang)];
    cz = [r + 0.08, 0.03, 0.03];
    h_sensor = patch('Parent', robot_tf, 'XData', cx, 'YData', cy, 'ZData', cz, ...
        'FaceColor', [0.2 0.85 0.3], 'FaceAlpha', 0.22, 'EdgeColor', [0.1 0.6 0.2], 'EdgeAlpha', 0.4);

    %% 4. Reference Path & Live Trajectory Trail
    plot3(ax, log.true_states(:,1), log.ref(:,1), 0.004*ones(size(log.t)), 'g--', 'LineWidth', 1.4);
    h_trail = plot3(ax, nan, nan, nan, 'b-', 'LineWidth', 2.4);
    h_hud   = title(ax, '', 'FontWeight', 'bold', 'FontSize', 12);

    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
    xlim(ax, [-0.5, L_road + 0.5]);
    ylim(ax, [y0 - 0.5, y1 + 0.5]);
    zlim(ax, [0, 1.2]);

    %% 5. Setup MP4 Writer
    is_mp4 = ~isempty(out_path) && endsWith(lower(out_path), '.mp4');
    if is_mp4
        vw = VideoWriter(out_path, 'MPEG-4');
        vw.FrameRate = 20;
        vw.Quality   = 95;
        open(vw);
    end

    state_names = {'FOLLOW RIGHT', 'SWITCH -> LEFT', 'FOLLOW LEFT', 'SWITCH -> RIGHT', 'FINISHED'};
    step_stride = 5; % 20 FPS real-time playback
    phi_L = 0.0;
    phi_R = 0.0;

    for k = 1:step_stride:length(log.t)
        xk  = log.true_states(k, 1);
        yk  = log.true_states(k, 2);
        thk = log.true_states(k, 3);
        vk  = log.true_states(k, 4);
        stk = max(1, min(5, round(log.ref(k, 4)) + 1));

        % Update 3D robot pose
        M = makehgtform('translate', [xk, yk, 0]) * makehgtform('zrotate', thk);
        set(robot_tf, 'Matrix', M);

        % Spin the real SolidWorks wheels based on wheel angular velocities
        if has_wheel_spin
            dt_frame = step_stride * p.dt;
            phi_R = phi_R + log.wheels(k, 1) * dt_frame;
            phi_L = phi_L + log.wheels(k, 2) * dt_frame;
            set(left_wheel_tf,  'Matrix', makehgtform('translate', [0,  wy, r]) * makehgtform('yrotate', phi_L));
            set(right_wheel_tf, 'Matrix', makehgtform('translate', [0, -wy, r]) * makehgtform('yrotate', phi_R));
        end

        % Update sensor cone color on obstacle detection
        if log.obs(k, 1) > 0.5
            set(h_sensor, 'FaceColor', [1.0 0.2 0.2], 'FaceAlpha', 0.35, 'EdgeColor', [0.8 0.1 0.1]);
        else
            set(h_sensor, 'FaceColor', [0.2 0.85 0.3], 'FaceAlpha', 0.20, 'EdgeColor', [0.1 0.6 0.2]);
        end

        % Update trajectory trail
        set(h_trail, 'XData', log.true_states(1:k, 1), ...
                     'YData', log.true_states(1:k, 2), ...
                     'ZData', 0.006 * ones(k, 1));

        % Update 3D Camera
        switch lower(cam_mode)
            case 'chase'
                campos(ax, [xk - 1.55, yk - 0.78, 0.92]);
                camtarget(ax, [xk + 1.05, 0.40, 0.12]);
                camva(ax, 38);
            case 'side'
                campos(ax, [xk + 0.25, yk - 1.85, 0.65]);
                camtarget(ax, [xk + 0.25, yk, 0.14]);
                camva(ax, 36);
            case 'front'
                campos(ax, [xk + 2.10, yk + 0.75, 0.75]);
                camtarget(ax, [xk, yk, 0.14]);
                camva(ax, 36);
            case 'top'
                campos(ax, [xk + 0.40, 0.40, 2.80]);
                camtarget(ax, [xk + 0.40, 0.40, 0.0]);
                camup(ax, [0 1 0]);
                camva(ax, 42);
            otherwise % 'overview'
                campos(ax, [5.0, -4.2, 3.8]);
                camtarget(ax, [5.0, 0.40, 0.10]);
                camva(ax, 36);
        end

        set(h_hud, 'String', sprintf('MCT443s 3D AMR (SolidWorks CAD) | Task %d | t = %.2fs | v = %.2f m/s | State: %s | Obs: %d', ...
            p.task_id, log.t(k), vk, state_names{stk}, log.obs(k,1)));

        drawnow;

        if is_mp4
            writeVideo(vw, getframe(fig));
        end
    end

    if is_mp4
        close(vw);
    end
    if ~show_window
        close(fig);
    end
end

%% Local 3D & STL Helpers
function M = urdf_tf(xyz, rpy)
    % URDF convention: T(xyz) * Rz(yaw) * Ry(pitch) * Rx(roll)
    M = makehgtform('translate', xyz) * ...
        makehgtform('zrotate', rpy(3)) * ...
        makehgtform('yrotate', rpy(2)) * ...
        makehgtform('xrotate', rpy(1));
end

function add_stl_mesh(parent, stl_file, M, face_col, reduce_ratio)
    tr = stlread(stl_file);
    V  = tr.Points;
    F  = tr.ConnectivityList;

    % Auto-detect mm vs m (SolidWorks sometimes exports mm)
    span = max(V) - min(V);
    if max(span) > 5.0
        V = V * 1e-3;
    end

    % Apply URDF static transform to vertices once
    Vh = [V, ones(size(V, 1), 1)] * M.';
    Vt = Vh(:, 1:3);

    hp = patch('Parent', parent, 'Faces', F, 'Vertices', Vt, ...
        'FaceColor', face_col, 'EdgeColor', 'none', ...
        'FaceLighting', 'gouraud', 'AmbientStrength', 0.35, ...
        'DiffuseStrength', 0.75, 'SpecularStrength', 0.25);

    % Decimate very dense CAD meshes slightly for smooth real-time playback
    if nargin >= 5 && reduce_ratio < 1.0 && size(F, 1) > 12000
        reducepatch(hp, reduce_ratio);
    end
end

function draw_tape_strip(parent, x0, x1, yc, w, col)
    patch('Parent', parent, ...
        'XData', [x0, x1, x1, x0], ...
        'YData', [yc-w/2, yc-w/2, yc+w/2, yc+w/2], ...
        'ZData', [0.002, 0.002, 0.002, 0.002], ...
        'FaceColor', col, 'EdgeColor', 'none');
end

function draw_box_3d(parent, xc, yc, zc, lx, ly, lz, fcol, ecol)
    hx = lx/2; hy = ly/2; hz = lz/2;
    V = [xc-hx, yc-hy, zc-hz;
         xc+hx, yc-hy, zc-hz;
         xc+hx, yc+hy, zc-hz;
         xc-hx, yc+hy, zc-hz;
         xc-hx, yc-hy, zc+hz;
         xc+hx, yc-hy, zc+hz;
         xc+hx, yc+hy, zc+hz;
         xc-hx, yc+hy, zc+hz];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Parent', parent, 'Vertices', V, 'Faces', F, ...
        'FaceColor', fcol, 'EdgeColor', ecol, 'LineWidth', 0.8);
end

function draw_wheel_3d(parent, xc, yc, zc, r, w)
    [X, Y, Z] = cylinder(r, 18);
    Xw = X + xc;
    Yw = (Z - 0.5) * w + yc;
    Zw = Y + zc;
    surf(Xw, Yw, Zw, 'Parent', parent, 'FaceColor', [0.15 0.15 0.17], 'EdgeColor', 'none');
    th = linspace(0, 2*pi, 18);
    patch('Parent', parent, 'XData', xc + r*cos(th), 'YData', (yc + w/2)*ones(size(th)), ...
        'ZData', zc + r*sin(th), 'FaceColor', [0.35 0.35 0.38], 'EdgeColor', 'k');
    patch('Parent', parent, 'XData', xc + r*cos(th), 'YData', (yc - w/2)*ones(size(th)), ...
        'ZData', zc + r*sin(th), 'FaceColor', [0.35 0.35 0.38], 'EdgeColor', 'k');
end
