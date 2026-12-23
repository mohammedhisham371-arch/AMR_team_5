function params = load_urdf_params(urdf_path, params)
% LOAD_URDF_PARAMS Automatically extracts AMR physical parameters from a
% .urdf or .urdf.xacro file.
%
% Supports:
%   - <xacro:property name="..." value="..."/> tags (e.g., amr.urdf.xacro)
%   - Standard URDF <link>, <joint>, <box>, <cylinder>, <mass> tags

    if ~isfile(urdf_path)
        warning('URDF/Xacro file not found: %s. Using default parameters.', urdf_path);
        return;
    end

    fprintf('[URDF] Loading robot parameters from: %s\n', urdf_path);
    txt = fileread(urdf_path);

    %% 1. Parse <xacro:property name="..." value="..."/> if present
    props = containers.Map();
    toks = regexp(txt, '<xacro:property\s+name="([^"]+)"\s+value="([^"]+)"', 'tokens');
    for i = 1:numel(toks)
        pname = toks{i}{1};
        pval  = str2double(toks{i}{2});
        if ~isnan(pval)
            props(pname) = pval;
        end
    end

    if isKey(props, 'wheel_radius'),     params.wheel_radius     = props('wheel_radius');     end
    if isKey(props, 'wheel_width'),      params.wheel_width      = props('wheel_width');      end
    if isKey(props, 'wheel_separation'), params.wheel_separation = props('wheel_separation'); end
    if isKey(props, 'caster_radius'),    params.caster_radius    = props('caster_radius');    end

    if isKey(props, 'chassis_mass')
        w_m = 0;
        if isKey(props, 'wheel_mass'), w_m = props('wheel_mass'); end
        params.mass = props('chassis_mass') + 2 * w_m;
    end

    %% 2. Parse wheel joint velocity limit if present: <limit effort="..." velocity="..."/>
    lim_tok = regexp(txt, '<limit[^>]*velocity="([^"]+)"', 'tokens', 'once');
    if ~isempty(lim_tok)
        w_wheel_max = str2double(lim_tok{1});
        if ~isnan(w_wheel_max) && w_wheel_max > 0
            params.v_max = min(params.v_max, params.wheel_radius * w_wheel_max);
        end
    end

    %% 3. Parse chassis collision/inertial box size
    box_tok = regexp(txt, '<box\s+size="([^"]+)"', 'tokens', 'once');
    if ~isempty(box_tok)
        sz = str2num(box_tok{1}); %#ok<ST2NM>
        if numel(sz) == 3
            % Check if chassis_joint has rpy rotation (-pi/2 0 pi/2) from SolidWorks
            if contains(txt, 'rpy="-${PI/2} 0 ${PI/2}"') || contains(txt, 'SolidWorks')
                % SolidWorks frame: x=width, y=height, z=length
                params.width          = sz(1);
                params.chassis_height = sz(2);
                params.length         = sz(3);
            else
                params.length         = max(sz(1), sz(2));
                params.width          = min(sz(1), sz(2));
                params.chassis_height = sz(3);
            end
        end
    end

    %% 4. Detect drive type (Ackermann steering joint vs Differential Drive)
    if ~isempty(regexp(txt, '<joint[^>]*name="[^"]*(steer|servo|ackermann)', 'once'))
        params.drive_type = 'ackermann';
    else
        params.drive_type = 'differential';
    end

    % Compute total outer width across tires
    if ~isfield(params, 'wheel_width')
        params.wheel_width = 0.035;
    end
    params.outer_width = max(params.width, params.wheel_separation + params.wheel_width);

    % Check against MCT443s Section 3.1 (30 cm max width for 40 cm lane)
    if params.outer_width > 0.30
        warning(['URDF outer width across wheels (%.3f m, chassis=%.3f m) exceeds ' ...
                 'Section 3.1 limit (0.300 m) for a 0.40 m lane!'], ...
                 params.outer_width, params.width);
    end

    fprintf('[URDF] Loaded -> Drive: %s | Chassis L=%.3fm, W=%.3fm, H=%.3fm\n', ...
        params.drive_type, params.length, params.width, params.chassis_height);
    fprintf('[URDF] Wheels -> R=%.3fm, W=%.3fm, Sep=%.4fm (Outer W=%.4fm) | Mass=%.2fkg | v_max=%.2fm/s\n', ...
        params.wheel_radius, params.wheel_width, params.wheel_separation, ...
        params.outer_width, params.mass, params.v_max);
end
