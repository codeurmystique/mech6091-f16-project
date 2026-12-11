%% F16_step2d_linear_blocks.m
% MECH 6091 F-16 project - Step 2d
%
% Build and verify:
%   F16_linear_lon.slx: thrust and elevator -> [V, alpha, theta, q]
%   F16_linear_lat.slx: aileron and rudder  -> [beta, phi, p, r]
%
% Input:
%   <project root>/figures/step2d/step2d_results.mat
%
% Outputs:
%   <project root>/linear/F16_linear_lon.slx
%   <project root>/linear/F16_linear_lat.slx
%   <project root>/figures/step2d_blocks/F16_linear_lon_check.png
%   <project root>/figures/step2d_blocks/F16_linear_lat_check.png
%
% Verification uses expm for a constant input and zero initial deviations.
% The script does not call lsim or sssim.

clearvars;
clc;

%% 1. Locate the project and load the Step 2d matrices

% Leave empty to search upward from this script's folder.
% If the script is stored outside the project, enter the project root here.
projectRoot = '';

if isempty(projectRoot)
    projectRoot = fileparts(mfilename('fullpath'));

    while ~isfile(fullfile(projectRoot, 'figures', 'step2d', ...
                           'step2d_results.mat'))
        parent = fileparts(projectRoot);

        if isempty(parent) || strcmp(parent, projectRoot)
            error('F16:Step2dInputMissing', ...
                ['Could not find figures/step2d/step2d_results.mat ' ...
                 'above the script folder.\nSet projectRoot near the ' ...
                 'top of this script to your F-16 project folder.']);
        end

        projectRoot = parent;
    end
end

inFile = fullfile(projectRoot, 'figures', 'step2d', 'step2d_results.mat');
mdlDir = fullfile(projectRoot, 'linear');
figDir = fullfile(projectRoot, 'figures', 'step2d_blocks');

assert(isfile(inFile), 'Step 2d results file not found:\n%s', inFile);
fprintf('Loading Step 2d matrices from:\n  %s\n', inFile);

S = load(inFile, 'A_lon', 'B_lon', 'A_lat', 'B_lat');

required = {'A_lon', 'B_lon', 'A_lat', 'B_lat'};
missing = required(~isfield(S, required));
if ~isempty(missing)
    error('F16:MissingMatrices', 'Missing matrices in MAT-file: %s', ...
          strjoin(missing, ', '));
end

validateattributes(S.A_lon, {'numeric'}, {'real','finite','size',[4 4]});
validateattributes(S.B_lon, {'numeric'}, {'real','finite','size',[4 2]});
validateattributes(S.A_lat, {'numeric'}, {'real','finite','size',[4 4]});
validateattributes(S.B_lat, {'numeric'}, {'real','finite','size',[4 2]});

ensureFolder(mdlDir);
ensureFolder(figDir);

%% 2. Define the two verification cases

r2d = 180/pi;
servoRate = 20.2;      % 1/s, surface actuator = 20.2/(s + 20.2)
stopTime = 10;         % s
maxStep = 0.01;        % s, maximum Simulink solver step

% Longitudinal state order: [V; alpha; theta; q].
% Input order: [thrust increment in lbf; elevator increment in deg].
lon.name       = 'F16_linear_lon';
lon.A          = S.A_lon;
lon.B          = S.B_lon;
lon.C          = diag([1 r2d r2d r2d]);
lon.inputs     = {'Thrust', 'Elevator'};
lon.hasServo   = [false true];
lon.command    = [0; 1];
lon.labels     = {'\Delta V (ft/s)', '\Delta\alpha (deg)', ...
                  '\Delta\theta (deg)', '\Delta q (deg/s)'};
lon.printNames = {'V (ft/s)', 'alpha (deg)', 'theta (deg)', 'q (deg/s)'};
lon.plotTitle  = 'Longitudinal linear block: +1 deg elevator step';

% Lateral state order: [beta; phi; p; r].
% Input order: [aileron increment in deg; rudder increment in deg].
lat.name       = 'F16_linear_lat';
lat.A          = S.A_lat;
lat.B          = S.B_lat;
lat.C          = r2d*eye(4);
lat.inputs     = {'Aileron', 'Rudder'};
lat.hasServo   = [true true];
lat.command    = [1; 0];
lat.labels     = {'\Delta\beta (deg)', '\Delta\phi (deg)', ...
                  '\Delta p (deg/s)', '\Delta r (deg/s)'};
lat.printNames = {'beta (deg)', 'phi (deg)', 'p (deg/s)', 'r (deg/s)'};
lat.plotTitle  = 'Lateral linear block: +1 deg aileron step';

cases = [lon lat];

%% 3. Build both Simulink models

for k = 1:numel(cases)
    buildLinear(cases(k), mdlDir, servoRate, stopTime, maxStep);
end

%% 4. Simulate and compare with the matrix-exponential reference

fprintf('\n===== Simulink vs matrix-exponential reference =====\n');

for k = 1:numel(cases)
    c = cases(k);

    simOut = sim(c.name);
    logged = simOut.get('y_out');

    % y_out is a timeseries containing a four-component output vector.
    t = logged.Time(:);
    ySim = logged.Data;

    assert(ismatrix(ySim) && size(ySim,1) == numel(t) && ...
           size(ySim,2) == 4, ...
           'Expected an N-by-4 output from %s.', c.name);
    assert(all(isfinite(ySim(:))), ...
           'Simulation output contains nonfinite values in %s.', c.name);

    % Evaluate the independent reference at exactly the same times.
    yRef = constantStepReference(c, servoRate, t);
    maxError = max(abs(ySim - yRef), [], 1);

    fprintf('\n%s\n', c.plotTitle);
    fprintf('  %-17s %20s\n', 'Output', 'Max. absolute error');

    for j = 1:4
        fprintf('  %-17s %20.8e\n', c.printNames{j}, maxError(j));
    end

    fig = figure('Name', c.name, 'Color', 'w', ...
                 'Position', [100 100 960 640]);
    tiles = tiledlayout(fig, 2, 2, ...
        'TileSpacing', 'compact', 'Padding', 'compact');

    for j = 1:4
        ax = nexttile(tiles);
        plot(ax, t, ySim(:,j), 'b-', 'LineWidth', 1.4);
        hold(ax, 'on');
        plot(ax, t, yRef(:,j), 'r--', 'LineWidth', 1.1);
        grid(ax, 'on');
        ylabel(ax, c.labels{j});

        if j > 2
            xlabel(ax, 'Time (s)');
        end

        if j == 1
            legend(ax, 'Simulink block', 'Matrix exponential', ...
                   'Location', 'best');
        end
    end

    title(tiles, c.plotTitle);
    pngFile = fullfile(figDir, [c.name '_check.png']);
    exportgraphics(fig, pngFile, 'Resolution', 300);
    fprintf('  Saved figure: %s\n', pngFile);
end

fprintf('\nModels saved in:\n  %s\n', mdlDir);
fprintf('Figures saved in:\n  %s\n', figDir);

open_system('F16_linear_lon');
open_system('F16_linear_lat');

%% Local functions

function buildLinear(c, mdlDir, servoRate, stopTime, maxStep)
    name = c.name;
    modelFile = fullfile(mdlDir, [name '.slx']);

    % Only close a previously generated copy of this same model.
    % Preserve unsaved edits and avoid closing an unrelated model.
    if bdIsLoaded(name)
        loadedFile = get_param(name, 'FileName');
        if ~strcmpi(loadedFile, modelFile) || ...
                strcmp(get_param(name, 'Dirty'), 'on')
            error('F16:ModelAlreadyOpen', ...
                ['A model named %s is open with unsaved changes or from ' ...
                 'another location. Save and close it before rebuilding.'], ...
                name);
        end
        close_system(name, 0);
    end

    new_system(name);

    try
        set_param(name, ...
            'StartTime', '0', ...
            'StopTime', num2str(stopTime,17), ...
            'SolverType', 'Variable-step', ...
            'Solver', 'ode45', ...
            'MaxStep', num2str(maxStep,17), ...
            'RelTol', '1e-8', ...
            'AbsTol', '1e-10', ...
            'ReturnWorkspaceOutputs', 'on');

        % Save the plant matrices with the generated model.
        ws = get_param(name, 'ModelWorkspace');
        assignin(ws, 'A', c.A);
        assignin(ws, 'B', c.B);
        assignin(ws, 'C', c.C);
        assignin(ws, 'D', zeros(4,2));

        add_block('simulink/Signal Routing/Mux', [name '/Inputs'], ...
            'Inputs', '2', 'Position', [330 80 335 160]);

        for i = 1:2
            y0 = 60 + (i-1)*80;
            stepName = [c.inputs{i} ' step'];

            add_block('simulink/Sources/Step', [name '/' stepName], ...
                'Time', '0', 'Before', '0', ...
                'After', num2str(c.command(i),17), ...
                'Position', [40 y0 85 y0+30]);

            inputPort = sprintf('Inputs/%d', i);

            if c.hasServo(i)
                servoName = [c.inputs{i} ' servo'];

                add_block('simulink/Continuous/Transfer Fcn', ...
                    [name '/' servoName], ...
                    'Numerator', num2str(servoRate,17), ...
                    'Denominator', mat2str([1 servoRate],17), ...
                    'Position', [150 y0-5 240 y0+35]);

                add_line(name, [stepName '/1'], [servoName '/1'], ...
                         'autorouting', 'on');
                add_line(name, [servoName '/1'], inputPort, ...
                         'autorouting', 'on');
            else
                add_line(name, [stepName '/1'], inputPort, ...
                         'autorouting', 'on');
            end
        end

        plantName = 'F-16 linear model';
        add_block('simulink/Continuous/State-Space', ...
            [name '/' plantName], ...
            'A', 'A', 'B', 'B', 'C', 'C', 'D', 'D', 'X0', '0', ...
            'Position', [400 90 520 150]);

        add_line(name, 'Inputs/1', [plantName '/1']);

        add_block('simulink/Sinks/To Workspace', [name '/y_out'], ...
            'VariableName', 'y_out', ...
            'SaveFormat', 'Timeseries', ...
            'MaxDataPoints', 'inf', ...
            'Decimation', '1', ...
            'Position', [600 70 695 100]);

        add_block('simulink/Sinks/Scope', [name '/Scope'], ...
            'Position', [600 140 645 180]);

        add_line(name, [plantName '/1'], 'y_out/1', 'autorouting', 'on');
        add_line(name, [plantName '/1'], 'Scope/1', 'autorouting', 'on');

        % Save after the entire diagram is built.
        save_system(name, modelFile);

    catch ME
        if bdIsLoaded(name)
            close_system(name, 0);
        end
        rethrow(ME);
    end
end

function yRef = constantStepReference(c, servoRate, t)
    % Aircraft:   xdot = A*x + B_surface*delta + B_direct*u_direct
    % Actuators:  delta_dot = -servoRate*delta + servoRate*u_surface
    %
    % The reference starts at zero deviation. Add one constant state,
    % equal to 1, to represent the step forcing for t >= 0.
    % This formulation also works when A has a pole at zero.

    surface = find(c.hasServo);
    direct  = find(~c.hasServo);

    nx = size(c.A,1);
    ns = numel(surface);

    Aaug = [c.A,          c.B(:,surface);
            zeros(ns,nx), -servoRate*eye(ns)];

    forcing = zeros(nx + ns, 1);
    if ~isempty(direct)
        forcing(1:nx) = c.B(:,direct)*c.command(direct);
    end
    forcing(nx+1:end) = servoRate*c.command(surface);

    F = [Aaug,              forcing;
         zeros(1,nx+ns),    0];

    initial = [zeros(nx+ns,1); 1];
    yRef = zeros(numel(t), size(c.C,1));

    for i = 1:numel(t)
        state = expm(F*t(i))*initial;
        yRef(i,:) = (c.C*state(1:nx)).';
    end
end

function ensureFolder(folder)
    if ~isfolder(folder)
        [ok, message] = mkdir(folder);
        if ~ok
            error('F16:CannotCreateFolder', ...
                  'Could not create folder:\n%s\n%s', folder, message);
        end
    end
end