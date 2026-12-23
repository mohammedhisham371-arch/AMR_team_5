%% RUN_ALL_TASKS  Master runner for MCT443s AMR MATLAB/Simulink Bonus
% Runs Task 1 (Lane Following) and Task 2 (Obstacle Avoidance with Lane Switching),
% verifies the Simulink model, prints Section 7 performance metrics, saves
% report-ready plots in results/, and optionally launches 2D animations.

clear; clc; close all;

% Set to true to play interactive 2D animation (set false for headless/batch run)
SHOW_ANIMATION = false;
EXPORT_GIF     = false;

% Optional: Point to your URDF/Xacro file exported from CAD
URDF_FILE = 'amr.urdf.xacro';

results_dir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~isfolder(results_dir)
    mkdir(results_dir);
end

fprintf('=============================================================\n');
fprintf('  MCT443s Autonomous Mobile Robot - MATLAB/Simulink Bonus\n');
fprintf('=============================================================\n\n');

%% 1. Run Task 1: Lane Following
params1 = robot_params(1, URDF_FILE);
[log1, m1] = run_matlab_sim(params1);
print_metrics('Task 1: Lane Following', m1);

%% 2. Run Task 2: Obstacle Avoidance with Lane Switching
params2 = robot_params(2, URDF_FILE);
[log2, m2] = run_matlab_sim(params2);
print_metrics('Task 2: Obstacle Avoidance', m2);

%% 3. Generate & Verify Simulink Model (.slx)
slx_path = fullfile(fileparts(mfilename('fullpath')), 'AMR_Navigation_Sim.slx');
if ~isfile(slx_path)
    build_simulink_model('AMR_Navigation_Sim');
end

fprintf('[Simulink] Running AMR_Navigation_Sim.slx for Task 2...\n');
assignin('base', 'sim_params', params2);
simOut = sim('AMR_Navigation_Sim', 'StopTime', '15.0');
slx_raw = squeeze(simOut.slx_state.Data);
if size(slx_raw, 1) == 5
    slx_pos = slx_raw.'; % [N x 5]
else
    slx_pos = slx_raw;
end
fprintf('[Simulink] Done! Final x = %.2f m, y = %.3f m (Target lane center: 0.200 m)\n\n', ...
    slx_pos(end, 1), slx_pos(end, 2));

%% 4. Save Report-Ready Plots (Section 9.1)
plot_results(log1, m1, fullfile(results_dir, 'Task1_LaneFollowing.png'));
plot_results(log2, m2, fullfile(results_dir, 'Task2_ObstacleAvoidance.png'));
fprintf('[Plots] Saved report figures to: %s\n', results_dir);

%% 5. Optional 2D Animation (for Project Video - Section 9.3)
if SHOW_ANIMATION || EXPORT_GIF
    gif_path = '';
    if EXPORT_GIF
        gif_path = fullfile(results_dir, 'Task2_Animation.gif');
    end
    animate_amr(log2, gif_path, SHOW_ANIMATION);
end

fprintf('\nAll simulations completed successfully!\n');

%% Helper: Print formatted metrics table
function print_metrics(title_str, m)
    fprintf('--- %s ---\n', title_str);
    fprintf('  Completed         : %s\n', string(m.completed));
    fprintf('  Completion Time   : %.2f s\n', m.completion_time);
    fprintf('  Max Cross-Track E : %.3f m (%.1f cm)\n', m.max_cte, m.max_cte*100);
    fprintf('  RMS Cross-Track E : %.3f m (%.1f cm)\n', m.rms_cte, m.rms_cte*100);
    fprintf('  Tape Touches      : %d (Penalty: %d marks)\n', m.tape_touches, m.tape_penalty);
    fprintf('  Obstacle Collision: %s\n', string(m.collision));
    fprintf('  Localization RMSE : %.4f m\n\n', m.loc_rmse_xy);
end
