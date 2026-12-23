function build_simulink_model(model_name)
% BUILD_SIMULINK_MODEL Builds a complete hierarchical Simulink model
% (AMR_Navigation_Sim.slx) with dedicated Subsystems for every AMR module:
%   1. Sensors_Simulation        (Camera, IMU, Encoders, Ultrasonic/LiDAR)
%   2. State_Estimation_Fusion   (Complementary Filter: Odometry + IMU + Camera)
%   3. Obstacle_Avoidance_FSM    (Sensor-triggered Task 1 & Task 2 Planner)
%   4. Motion_Controllers        (Speed PID + Lateral/Heading Controller)
%   5. Vehicle_Kinematics_Plant  (Motor Lags + Differential Kinematics + Wheel Speeds)
%
% Uses only base Simulink blocks (zero extra toolboxes required).

    if nargin < 1 || isempty(model_name)
        model_name = 'AMR_Navigation_Sim';
    end

    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end
    slx_file = fullfile(fileparts(mfilename('fullpath')), [model_name '.slx']);
    if isfile(slx_file)
        delete(slx_file);
    end

    fprintf('[Simulink] Building hierarchical 5-subsystem model: %s.slx ...\n', model_name);
    new_system(model_name);
    open_system(model_name);

    set_param(model_name, ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'ode4', ...
        'FixedStep', '0.01', ...
        'StartTime', '0.0', ...
        'StopTime', '15.0', ...
        'PreLoadFcn', 'if ~exist(''sim_params'',''var''), sim_params = robot_params(2); end');

    %% ========================================================================
    %  TOP-LEVEL SUBSYSTEMS & SOURCES
    %% ========================================================================
    % Task selector constant (1 = Lane Following, 2 = Obstacle Avoidance)
    add_block('simulink/Sources/Constant', [model_name '/Task_ID'], ...
        'Position', [30, 145, 95, 175], 'Value', 'sim_params.task_id', ...
        'BackgroundColor', 'lightBlue');

    % 1. Obstacle Avoidance FSM Subsystem
    fsm_sys = [model_name '/1_Obstacle_Avoidance_FSM'];
    add_block('simulink/Ports & Subsystems/Subsystem', fsm_sys, ...
        'Position', [160, 130, 320, 240], 'BackgroundColor', '[0.95 0.90 0.75]');
    clear_subsystem(fsm_sys);
    build_fsm_subsystem(fsm_sys);

    % 2. Motion Controllers Subsystem (Speed PID + Lateral/Heading Control)
    ctrl_sys = [model_name '/2_Motion_Controllers'];
    add_block('simulink/Ports & Subsystems/Subsystem', ctrl_sys, ...
        'Position', [390, 130, 560, 240], 'BackgroundColor', '[0.80 0.92 0.98]');
    clear_subsystem(ctrl_sys);
    build_controller_subsystem(ctrl_sys);

    % 3. Vehicle Kinematics & Actuator Plant Subsystem
    veh_sys = [model_name '/3_Vehicle_Kinematics_Plant'];
    add_block('simulink/Ports & Subsystems/Subsystem', veh_sys, ...
        'Position', [630, 130, 815, 240], 'BackgroundColor', '[0.82 0.95 0.82]');
    clear_subsystem(veh_sys);
    build_vehicle_subsystem(veh_sys);

    % 4. Sensors Simulation Subsystem (Feedback)
    sens_sys = [model_name '/4_Sensors_Simulation'];
    add_block('simulink/Ports & Subsystems/Subsystem', sens_sys, ...
        'Position', [520, 320, 700, 410], 'Orientation', 'left', ...
        'BackgroundColor', '[0.98 0.86 0.86]');
    clear_subsystem(sens_sys);
    build_sensors_subsystem(sens_sys);

    % 5. State Estimation / Sensor Fusion Subsystem (Feedback)
    est_sys = [model_name '/5_State_Estimation_Fusion'];
    add_block('simulink/Ports & Subsystems/Subsystem', est_sys, ...
        'Position', [240, 320, 430, 410], 'Orientation', 'left', ...
        'BackgroundColor', '[0.90 0.85 0.98]');
    clear_subsystem(est_sys);
    build_estimator_subsystem(est_sys);

    %% ========================================================================
    %  TOP-LEVEL SCOPES & WORKSPACE LOGGERS
    %% ========================================================================
    add_block('simulink/Sinks/Scope', [model_name '/Scope_Pose_XYTheta'], ...
        'Position', [900, 75, 945, 115]);
    add_block('simulink/Sinks/Scope', [model_name '/Scope_Wheel_Speeds'], ...
        'Position', [900, 250, 945, 290]);
    add_block('simulink/Sinks/Scope', [model_name '/Scope_Control_Cmds'], ...
        'Position', [590, 45, 635, 85]);

    add_block('simulink/Sinks/To Workspace', [model_name '/Log_State'], ...
        'Position', [900, 145, 980, 175], 'VariableName', 'slx_state', 'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', [model_name '/Log_Wheels'], ...
        'Position', [900, 195, 980, 225], 'VariableName', 'slx_wheels', 'SaveFormat', 'Timeseries');
    add_block('simulink/Sinks/To Workspace', [model_name '/Log_Ref'], ...
        'Position', [365, 45, 445, 75], 'VariableName', 'slx_ref', 'SaveFormat', 'Timeseries');

    %% ========================================================================
    %  TOP-LEVEL CONNECTIONS
    %% ========================================================================
    % Forward path
    add_line(model_name, 'Task_ID/1',                    '1_Obstacle_Avoidance_FSM/1',   'autorouting', 'on');
    add_line(model_name, '5_State_Estimation_Fusion/1',  '1_Obstacle_Avoidance_FSM/2',   'autorouting', 'on');
    add_line(model_name, '4_Sensors_Simulation/2',       '1_Obstacle_Avoidance_FSM/3',   'autorouting', 'on');

    add_line(model_name, '1_Obstacle_Avoidance_FSM/1',   '2_Motion_Controllers/1',       'autorouting', 'on');
    add_line(model_name, '5_State_Estimation_Fusion/1',  '2_Motion_Controllers/2',       'autorouting', 'on');

    add_line(model_name, '2_Motion_Controllers/1',       '3_Vehicle_Kinematics_Plant/1', 'autorouting', 'on');
    add_line(model_name, '2_Motion_Controllers/2',       '3_Vehicle_Kinematics_Plant/2', 'autorouting', 'on');

    % Feedback path (Plant -> Sensors -> State Estimator)
    add_line(model_name, '3_Vehicle_Kinematics_Plant/1', '4_Sensors_Simulation/1',       'autorouting', 'on');
    add_line(model_name, 'Task_ID/1',                    '4_Sensors_Simulation/2',       'autorouting', 'on');
    add_line(model_name, '4_Sensors_Simulation/1',       '5_State_Estimation_Fusion/1',  'autorouting', 'on');

    % Scopes & Loggers
    add_line(model_name, '3_Vehicle_Kinematics_Plant/1', 'Scope_Pose_XYTheta/1',         'autorouting', 'on');
    add_line(model_name, '3_Vehicle_Kinematics_Plant/1', 'Log_State/1',                  'autorouting', 'on');
    add_line(model_name, '3_Vehicle_Kinematics_Plant/2', 'Log_Wheels/1',                 'autorouting', 'on');
    add_line(model_name, '3_Vehicle_Kinematics_Plant/2', 'Scope_Wheel_Speeds/1',         'autorouting', 'on');
    add_line(model_name, '1_Obstacle_Avoidance_FSM/1',   'Log_Ref/1',                    'autorouting', 'on');
    add_line(model_name, '2_Motion_Controllers/1',       'Scope_Control_Cmds/1',         'autorouting', 'on');

    save_system(model_name, slx_file);
    fprintf('[Simulink] Saved hierarchical model: %s\n', slx_file);
end

%% ============================================================================
%  SUBSYSTEM BUILDERS
%% ============================================================================
function clear_subsystem(sys)
    lines = find_system(sys, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
    for i = 1:numel(lines), delete_line(lines(i)); end
    blks = find_system(sys, 'SearchDepth', 1, 'Type', 'block');
    for i = 1:numel(blks)
        if ~strcmp(blks{i}, sys)
            delete_block(blks{i});
        end
    end
end

%% 1. Obstacle Avoidance FSM Subsystem
function build_fsm_subsystem(sys)
    add_block('simulink/Sources/In1',  [sys '/Task_ID'],      'Position', [40, 60,  70, 74]);
    add_block('simulink/Sources/In1',  [sys '/Est_Pose'],     'Position', [40, 110, 70, 124]);
    add_block('simulink/Sources/In1',  [sys '/Obs_Detected'], 'Position', [40, 160, 70, 174]);
    add_block('simulink/Sinks/Out1',   [sys '/Ref_Out'],      'Position', [460, 100, 490, 114]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/Lane_Switch_FSM'], ...
        'Position', [170, 60, 350, 210]);
    add_block('simulink/Discrete/Unit Delay', [sys '/FSM_Memory'], ...
        'Position', [235, 250, 280, 285], 'Orientation', 'left', ...
        'InitialCondition', '[0; 0; 0.2; 0.2]', 'SampleTime', '0.01');

    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [sys '/Lane_Switch_FSM']);
    ch.Script = strjoin({
        'function [ref_out, fsm_next] = lane_fsm(task_id, pose_est, obs_det, fsm_prev)'
        'x = pose_est(1); y = pose_est(2);'
        'st = fsm_prev(1); x_start = fsm_prev(2); y_start = fsm_prev(3); y_goal = fsm_prev(4);'
        'L_sw = 1.45; v_target = 0.78;'
        'if x >= 10.0, st = 4; end'
        'y_ref = 0.20; theta_ref = 0.0; v_ref = v_target;'
        'if st == 0 % FOLLOW_RIGHT'
        '    y_ref = 0.20; theta_ref = 0.0; v_ref = v_target;'
        '    if task_id > 1.5 && obs_det > 0.5'
        '        st = 1; x_start = x; y_start = y; y_goal = 0.60;'
        '    end'
        'elseif st == 1 % SWITCH_TO_LEFT'
        '    s = (x - x_start) / L_sw;'
        '    if s >= 1.0, s = 1.0; st = 2; elseif s < 0.0, s = 0.0; end'
        '    dy = y_goal - y_start;'
        '    y_ref     = y_start + dy * 0.5 * (1 - cos(pi * s));'
        '    theta_ref = atan(dy * 0.5 * (pi / L_sw) * sin(pi * s));'
        '    v_ref     = 0.85 * v_target;'
        'elseif st == 2 % FOLLOW_LEFT'
        '    y_ref = 0.60; theta_ref = 0.0; v_ref = v_target;'
        '    if task_id > 1.5 && obs_det > 0.5'
        '        st = 3; x_start = x; y_start = y; y_goal = 0.20;'
        '    end'
        'elseif st == 3 % SWITCH_TO_RIGHT'
        '    s = (x - x_start) / L_sw;'
        '    if s >= 1.0, s = 1.0; st = 0; elseif s < 0.0, s = 0.0; end'
        '    dy = y_goal - y_start;'
        '    y_ref     = y_start + dy * 0.5 * (1 - cos(pi * s));'
        '    theta_ref = atan(dy * 0.5 * (pi / L_sw) * sin(pi * s));'
        '    v_ref     = 0.85 * v_target;'
        'else % FINISHED'
        '    y_ref = y_goal; theta_ref = 0.0; v_ref = 0.0;'
        'end'
        'ref_out  = [y_ref; theta_ref; v_ref; st];'
        'fsm_next = [st; x_start; y_start; y_goal];'
        'end'
    }, newline);

    add_line(sys, 'Task_ID/1',          'Lane_Switch_FSM/1', 'autorouting', 'on');
    add_line(sys, 'Est_Pose/1',         'Lane_Switch_FSM/2', 'autorouting', 'on');
    add_line(sys, 'Obs_Detected/1',     'Lane_Switch_FSM/3', 'autorouting', 'on');
    add_line(sys, 'FSM_Memory/1',       'Lane_Switch_FSM/4', 'autorouting', 'on');
    add_line(sys, 'Lane_Switch_FSM/2',  'FSM_Memory/1',      'autorouting', 'on');
    add_line(sys, 'Lane_Switch_FSM/1',  'Ref_Out/1',         'autorouting', 'on');
end

%% 2. Motion Controllers Subsystem (Visible Speed PID + Lateral/Heading Control)
function build_controller_subsystem(sys)
    add_block('simulink/Sources/In1', [sys '/Ref_In'],   'Position', [30, 120, 60, 134]);
    add_block('simulink/Sources/In1', [sys '/Est_Pose'], 'Position', [30, 260, 60, 274]);
    add_block('simulink/Sinks/Out1',  [sys '/v_cmd'],    'Position', [620, 110, 650, 124]);
    add_block('simulink/Sinks/Out1',  [sys '/w_cmd'],    'Position', [620, 260, 650, 274]);

    % Demux Ref_In = [y_ref; theta_ref; v_ref; state]
    add_block('simulink/Signal Routing/Demux', [sys '/Demux_Ref'], ...
        'Position', [100, 75, 105, 175], 'Outputs', '4');
    % Demux Est_Pose = [x; y; theta; v]
    add_block('simulink/Signal Routing/Demux', [sys '/Demux_Pose'], ...
        'Position', [100, 215, 105, 315], 'Outputs', '4');

    % --- A. Longitudinal Speed PID Controller (Visible P + I + FF blocks) ---
    add_block('simulink/Math Operations/Sum', [sys '/Sum_e_v'], ...
        'Position', [200, 110, 220, 130], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain', [sys '/Kp_v'], ...
        'Position', [270, 70, 320, 100], 'Gain', '2.5');
    add_block('simulink/Math Operations/Gain', [sys '/Ki_v'], ...
        'Position', [270, 120, 320, 150], 'Gain', '1.2');
    add_block('simulink/Continuous/Integrator', [sys '/Int_e_v'], ...
        'Position', [350, 120, 385, 150], 'LimitOutput', 'on', ...
        'UpperSaturationLimit', '0.5', 'LowerSaturationLimit', '-0.5');
    add_block('simulink/Math Operations/Sum', [sys '/Sum_Speed_PID'], ...
        'Position', [430, 100, 455, 140], 'Inputs', '+++');
    add_block('simulink/Discontinuities/Saturation', [sys '/Sat_Speed'], ...
        'Position', [510, 103, 550, 133], 'UpperLimit', '0.98', 'LowerLimit', '0.0');

    % --- B. Lateral & Heading Controller (Visible Stanley + Heading blocks) ---
    add_block('simulink/Math Operations/Sum', [sys '/Sum_e_y'], ...
        'Position', [200, 220, 220, 240], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Sum', [sys '/Sum_e_theta'], ...
        'Position', [200, 290, 220, 310], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain', [sys '/K_lateral'], ...
        'Position', [290, 215, 350, 245], 'Gain', '10.8');
    add_block('simulink/Math Operations/Gain', [sys '/K_heading'], ...
        'Position', [290, 285, 350, 315], 'Gain', '3.2');
    add_block('simulink/Math Operations/Sum', [sys '/Sum_Steer'], ...
        'Position', [430, 248, 455, 288], 'Inputs', '++');
    add_block('simulink/Discontinuities/Saturation', [sys '/Sat_YawRate'], ...
        'Position', [510, 253, 550, 283], 'UpperLimit', '2.60', 'LowerLimit', '-2.60');

    % Connect Demuxes
    add_line(sys, 'Ref_In/1',   'Demux_Ref/1',  'autorouting', 'on');
    add_line(sys, 'Est_Pose/1', 'Demux_Pose/1', 'autorouting', 'on');

    % Speed PID wiring (Ref_In(3)=v_ref, Est_Pose(4)=v)
    add_line(sys, 'Demux_Ref/3',     'Sum_e_v/1',        'autorouting', 'on');
    add_line(sys, 'Demux_Pose/4',    'Sum_e_v/2',        'autorouting', 'on');
    add_line(sys, 'Sum_e_v/1',       'Kp_v/1',           'autorouting', 'on');
    add_line(sys, 'Sum_e_v/1',       'Ki_v/1',           'autorouting', 'on');
    add_line(sys, 'Ki_v/1',          'Int_e_v/1',        'autorouting', 'on');
    add_line(sys, 'Demux_Ref/3',     'Sum_Speed_PID/1',  'autorouting', 'on');
    add_line(sys, 'Kp_v/1',          'Sum_Speed_PID/2',  'autorouting', 'on');
    add_line(sys, 'Int_e_v/1',       'Sum_Speed_PID/3',  'autorouting', 'on');
    add_line(sys, 'Sum_Speed_PID/1', 'Sat_Speed/1',      'autorouting', 'on');
    add_line(sys, 'Sat_Speed/1',     'v_cmd/1',          'autorouting', 'on');

    % Lateral + Heading wiring (Ref(1)=y_ref, Pose(2)=y, Ref(2)=theta_ref, Pose(3)=theta)
    add_line(sys, 'Demux_Ref/1',   'Sum_e_y/1',     'autorouting', 'on');
    add_line(sys, 'Demux_Pose/2',  'Sum_e_y/2',     'autorouting', 'on');
    add_line(sys, 'Demux_Ref/2',   'Sum_e_theta/1', 'autorouting', 'on');
    add_line(sys, 'Demux_Pose/3',  'Sum_e_theta/2', 'autorouting', 'on');
    add_line(sys, 'Sum_e_y/1',     'K_lateral/1',   'autorouting', 'on');
    add_line(sys, 'Sum_e_theta/1', 'K_heading/1',   'autorouting', 'on');
    add_line(sys, 'K_lateral/1',   'Sum_Steer/1',   'autorouting', 'on');
    add_line(sys, 'K_heading/1',   'Sum_Steer/2',   'autorouting', 'on');
    add_line(sys, 'Sum_Steer/1',   'Sat_YawRate/1', 'autorouting', 'on');
    add_line(sys, 'Sat_YawRate/1', 'w_cmd/1',       'autorouting', 'on');
end

%% 3. Vehicle Kinematics & Actuator Plant Subsystem (Transfer Fcns + Integrators + Wheels)
function build_vehicle_subsystem(sys)
    add_block('simulink/Sources/In1', [sys '/v_cmd'],      'Position', [30, 85,  60, 99]);
    add_block('simulink/Sources/In1', [sys '/w_cmd'],      'Position', [30, 215, 60, 229]);
    add_block('simulink/Sinks/Out1',  [sys '/True_State'], 'Position', [700, 140, 730, 154]);
    add_block('simulink/Sinks/Out1',  [sys '/Wheel_RPM'],  'Position', [700, 290, 730, 304]);

    % Motor First-Order Transfer Functions (tau_v = 0.08 s, tau_w = 0.06 s)
    add_block('simulink/Continuous/Transfer Fcn', [sys '/Motor_Linear_Lag'], ...
        'Position', [120, 75, 200, 110], 'Numerator', '[1]', 'Denominator', '[0.08 1]');
    add_block('simulink/Continuous/Transfer Fcn', [sys '/Motor_Yaw_Lag'], ...
        'Position', [120, 205, 200, 240], 'Numerator', '[1]', 'Denominator', '[0.06 1]');

    % Differential Drive Kinematics: x_dot = v*cos(theta), y_dot = v*sin(theta), theta_dot = w
    add_block('simulink/Continuous/Integrator', [sys '/Int_Theta'], ...
        'Position', [300, 208, 335, 238], 'InitialCondition', 'sim_params.theta0');
    add_block('simulink/Math Operations/Trigonometric Function', [sys '/Cos_Theta'], ...
        'Position', [385, 130, 420, 160], 'Operator', 'cos');
    add_block('simulink/Math Operations/Trigonometric Function', [sys '/Sin_Theta'], ...
        'Position', [385, 185, 420, 215], 'Operator', 'sin');
    add_block('simulink/Math Operations/Product', [sys '/Prod_Vx'], ...
        'Position', [465, 90, 495, 125]);
    add_block('simulink/Math Operations/Product', [sys '/Prod_Vy'], ...
        'Position', [465, 155, 495, 190]);
    add_block('simulink/Continuous/Integrator', [sys '/Int_X'], ...
        'Position', [535, 93, 570, 123], 'InitialCondition', 'sim_params.x0');
    add_block('simulink/Continuous/Integrator', [sys '/Int_Y'], ...
        'Position', [535, 158, 570, 188], 'InitialCondition', 'sim_params.y0');

    % Mux True_State = [x; y; theta; v; w]
    add_block('simulink/Signal Routing/Mux', [sys '/Mux_State'], ...
        'Position', [635, 85, 640, 215], 'Inputs', '5');

    % Wheel Angular Velocity Equations (from amr.urdf.xacro: r=0.049, W=0.3426)
    % w_R = (v + W/2 * w)/r , w_L = (v - W/2 * w)/r
    add_block('simulink/Math Operations/Gain', [sys '/Half_Track_W'], ...
        'Position', [270, 290, 345, 320], 'Gain', 'sim_params.wheel_separation/2');
    add_block('simulink/Math Operations/Sum', [sys '/Sum_vR'], ...
        'Position', [395, 270, 415, 290], 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', [sys '/Sum_vL'], ...
        'Position', [395, 315, 415, 335], 'Inputs', '+-');
    add_block('simulink/Math Operations/Gain', [sys '/Inv_Radius_R'], ...
        'Position', [465, 265, 540, 295], 'Gain', '1/sim_params.wheel_radius');
    add_block('simulink/Math Operations/Gain', [sys '/Inv_Radius_L'], ...
        'Position', [465, 310, 540, 340], 'Gain', '1/sim_params.wheel_radius');
    add_block('simulink/Signal Routing/Mux', [sys '/Mux_Wheels'], ...
        'Position', [620, 270, 625, 330], 'Inputs', '2');

    % Wiring
    add_line(sys, 'v_cmd/1',           'Motor_Linear_Lag/1', 'autorouting', 'on');
    add_line(sys, 'w_cmd/1',           'Motor_Yaw_Lag/1',    'autorouting', 'on');
    add_line(sys, 'Motor_Yaw_Lag/1',   'Int_Theta/1',        'autorouting', 'on');
    add_line(sys, 'Int_Theta/1',       'Cos_Theta/1',        'autorouting', 'on');
    add_line(sys, 'Int_Theta/1',       'Sin_Theta/1',        'autorouting', 'on');
    add_line(sys, 'Motor_Linear_Lag/1','Prod_Vx/1',          'autorouting', 'on');
    add_line(sys, 'Cos_Theta/1',       'Prod_Vx/2',          'autorouting', 'on');
    add_line(sys, 'Motor_Linear_Lag/1','Prod_Vy/1',          'autorouting', 'on');
    add_line(sys, 'Sin_Theta/1',       'Prod_Vy/2',          'autorouting', 'on');
    add_line(sys, 'Prod_Vx/1',         'Int_X/1',            'autorouting', 'on');
    add_line(sys, 'Prod_Vy/1',         'Int_Y/1',            'autorouting', 'on');

    add_line(sys, 'Int_X/1',           'Mux_State/1',        'autorouting', 'on');
    add_line(sys, 'Int_Y/1',           'Mux_State/2',        'autorouting', 'on');
    add_line(sys, 'Int_Theta/1',       'Mux_State/3',        'autorouting', 'on');
    add_line(sys, 'Motor_Linear_Lag/1','Mux_State/4',        'autorouting', 'on');
    add_line(sys, 'Motor_Yaw_Lag/1',   'Mux_State/5',        'autorouting', 'on');
    add_line(sys, 'Mux_State/1',       'True_State/1',       'autorouting', 'on');

    % Wheel speed wiring
    add_line(sys, 'Motor_Yaw_Lag/1',   'Half_Track_W/1',     'autorouting', 'on');
    add_line(sys, 'Motor_Linear_Lag/1','Sum_vR/1',           'autorouting', 'on');
    add_line(sys, 'Half_Track_W/1',    'Sum_vR/2',           'autorouting', 'on');
    add_line(sys, 'Motor_Linear_Lag/1','Sum_vL/1',           'autorouting', 'on');
    add_line(sys, 'Half_Track_W/1',    'Sum_vL/2',           'autorouting', 'on');
    add_line(sys, 'Sum_vR/1',          'Inv_Radius_R/1',     'autorouting', 'on');
    add_line(sys, 'Sum_vL/1',          'Inv_Radius_L/1',     'autorouting', 'on');
    add_line(sys, 'Inv_Radius_R/1',    'Mux_Wheels/1',       'autorouting', 'on');
    add_line(sys, 'Inv_Radius_L/1',    'Mux_Wheels/2',       'autorouting', 'on');
    add_line(sys, 'Mux_Wheels/1',      'Wheel_RPM/1',        'autorouting', 'on');
end

%% 4. Sensors Simulation Subsystem (Camera + IMU + Encoders + Ultrasonic/LiDAR)
function build_sensors_subsystem(sys)
    add_block('simulink/Sources/In1',  [sys '/True_State'],   'Position', [40, 85,  70, 99]);
    add_block('simulink/Sources/In1',  [sys '/Task_ID'],      'Position', [40, 155, 70, 169]);
    add_block('simulink/Sinks/Out1',   [sys '/Sensor_Meas'],  'Position', [460, 85,  490, 99]);
    add_block('simulink/Sinks/Out1',   [sys '/Obs_Detected'], 'Position', [460, 155, 490, 169]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/Camera_IMU_Enc_Ultrasonic'], ...
        'Position', [170, 60, 360, 190]);

    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [sys '/Camera_IMU_Enc_Ultrasonic']);
    ch.Script = strjoin({
        'function [sensor_meas, obs_det] = sensors_model(state, task_id)'
        '% Simulates Camera (y), IMU (theta), Wheel Encoders (v, w), and Ultrasonic/LiDAR'
        'x = state(1); y = state(2); theta = state(3); v = state(4); w = state(5);'
        'sensor_meas = [x; y; theta; v; w];'
        'obs_det = 0.0;'
        'if task_id > 1.5'
        '    obstacles = [4.0, 0.20, 0.22, 0.20;'
        '                 8.0, 0.60, 0.22, 0.20];'
        '    ct = cos(theta); st = sin(theta);'
        '    for k = 1:2'
        '        dx_w = obstacles(k,1) - x;'
        '        dy_w = obstacles(k,2) - y;'
        '        dx_b =  ct*dx_w + st*dy_w;'
        '        dy_b = -st*dx_w + ct*dy_w;'
        '        dist_front = dx_b - 0.5*obstacles(k,3) - 0.2485;'
        '        if dist_front > 0 && dist_front <= 1.80 && abs(dy_b) <= 0.26'
        '            obs_det = 1.0;'
        '        end'
        '    end'
        'end'
        'end'
    }, newline);

    add_line(sys, 'True_State/1',                'Camera_IMU_Enc_Ultrasonic/1', 'autorouting', 'on');
    add_line(sys, 'Task_ID/1',                   'Camera_IMU_Enc_Ultrasonic/2', 'autorouting', 'on');
    add_line(sys, 'Camera_IMU_Enc_Ultrasonic/1', 'Sensor_Meas/1',               'autorouting', 'on');
    add_line(sys, 'Camera_IMU_Enc_Ultrasonic/2', 'Obs_Detected/1',              'autorouting', 'on');
end

%% 5. State Estimation / Sensor Fusion Subsystem (Complementary Filter)
function build_estimator_subsystem(sys)
    add_block('simulink/Sources/In1',  [sys '/Sensor_Meas'], 'Position', [40, 100, 70, 114]);
    add_block('simulink/Sinks/Out1',   [sys '/Est_Pose'],    'Position', [460, 100, 490, 114]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/Complementary_Filter'], ...
        'Position', [170, 65, 360, 165]);
    add_block('simulink/Discrete/Unit Delay', [sys '/Prev_Estimate'], ...
        'Position', [240, 205, 285, 240], 'Orientation', 'left', ...
        'InitialCondition', '[sim_params.x0; sim_params.y0; sim_params.theta0; 0]', ...
        'SampleTime', '0.01');

    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [sys '/Complementary_Filter']);
    ch.Script = strjoin({
        'function est_next = sensor_fusion(meas, est_prev)'
        '% Fuses Wheel Odometry (v, w) with IMU (theta) and Camera (y)'
        'dt = 0.01;'
        'y_cam = meas(2); theta_imu = meas(3); v_enc = meas(4); w_enc = meas(5);'
        'theta_odom = est_prev(3) + w_enc * dt;'
        'yaw_diff   = atan2(sin(theta_imu - theta_odom), cos(theta_imu - theta_odom));'
        'theta_est  = atan2(sin(theta_odom + 0.85*yaw_diff), cos(theta_odom + 0.85*yaw_diff));'
        'x_est = est_prev(1) + v_enc * cos(theta_est) * dt;'
        'y_pred = est_prev(2) + v_enc * sin(theta_est) * dt;'
        'y_est  = 0.28 * y_pred + 0.72 * y_cam;'
        'est_next = [x_est; y_est; theta_est; v_enc];'
        'end'
    }, newline);

    add_line(sys, 'Sensor_Meas/1',         'Complementary_Filter/1', 'autorouting', 'on');
    add_line(sys, 'Prev_Estimate/1',       'Complementary_Filter/2', 'autorouting', 'on');
    add_line(sys, 'Complementary_Filter/1','Prev_Estimate/1',        'autorouting', 'on');
    add_line(sys, 'Complementary_Filter/1','Est_Pose/1',             'autorouting', 'on');
end
