%% DEMO_VIEWS  Runs Task 1 & Task 2 and displays multiple 3D camera views.
cd(fileparts(mfilename('fullpath')));

[log1, ~] = run_matlab_sim(robot_params(1));
[log2, ~] = run_matlab_sim(robot_params(2));

% Task 1 - Chase Cam
animate_amr_3d(log1, '', true, 'chase');

% Task 2 - Multiple Views
animate_amr_3d(log2, '', true, 'chase');
animate_amr_3d(log2, '', true, 'side');
animate_amr_3d(log2, '', true, 'front');
animate_amr_3d(log2, '', true, 'top');
animate_amr_3d(log2, '', true, 'overview');
