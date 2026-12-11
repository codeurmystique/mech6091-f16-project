function outDir = F16_step3f_bank(projectRoot, step3eFile, resultsRoot)
% F16_step3f_bank
% MECH 6091 - Step 3f: nonlinear F-16 bank-angle hold.
%
% Run from the MATLAB Command Window:
%   out3f = F16_step3f_bank();
%
% To use a specific Step 3e run:
%   out3f = F16_step3f_bank([], fullfile(out3e,'step3e_roll_hold.mat'));
%
% To specify all paths:
%   out3f = F16_step3f_bank(projectRoot, step3eFile, resultsRoot);

%% 1. Resolve projectRoot before using it

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(mfilename('fullpath'));

    while ~isfile(fullfile(projectRoot, 'course_model', 'F16Block.mdl'))
        parent = fileparts(projectRoot);

        if isempty(parent) || strcmp(parent, projectRoot)
            error('F16:ProjectRootNotFound', ...
                ['Could not locate course_model/F16Block.mdl above ' ...
                 'F16_step3f_bank.m.\nPass the project folder as argument 1.']);
        end

        projectRoot = parent;
    end
end

projectRoot = absoluteFolder(projectRoot);
pkg = fullfile(projectRoot, 'course_model');
sourceModel = fullfile(pkg, 'F16Block.mdl');

if ~isfile(sourceModel)
    error('F16:MissingCourseModel', ...
          'The course model was not found:\n%s', sourceModel);
end

%% 2. Locate the intended Step 3e run

if nargin < 2 || isempty(step3eFile)
    searchRoot = fullfile(projectRoot, 'figures', 'step3e');
    files = dir(fullfile(searchRoot, '**', 'step3e_roll_hold.mat'));
    files = files(~[files.isdir]);

    if numel(files) == 1
        step3eFile = fullfile(files(1).folder, files(1).name);

    elseif numel(files) > 1
        paths = fullfile({files.folder}, {files.name});

        [idx, selected] = listdlg( ...
            'Name', 'Select Step 3e run', ...
            'PromptString', 'Select the linear run to compare with Step 3f:', ...
            'SelectionMode', 'single', ...
            'ListString', paths, ...
            'ListSize', [850 220]);

        if ~selected
            error('F16:NoStep3eSelected', 'No Step 3e run was selected.');
        end

        step3eFile = paths{idx};

    else
        fprintf('No step3e_roll_hold.mat found under:\n  %s\n', searchRoot);

        [fileName, folderName] = uigetfile( ...
            {'*.mat', 'MATLAB result files (*.mat)'}, ...
            'Select the saved Step 3e roll-hold result', ...
            [projectRoot filesep]);

        if isequal(fileName, 0)
            error('F16:MissingStep3e', ...
                ['Step 3f requires step3e_roll_hold.mat. Run Step 3e ' ...
                 'or pass its saved MAT-file as argument 2.']);
        end

        step3eFile = fullfile(folderName, fileName);
    end
end

if ~isfile(step3eFile)
    error('F16:MissingStep3e', ...
          'The specified Step 3e file does not exist:\n%s', step3eFile);
end

% Record the absolute input path before changing to course_model.
[ok, fileInfo] = fileattrib(step3eFile);
assert(ok, 'Could not resolve the Step 3e file path.');
step3eFile = fileInfo.Name;

fprintf('Project folder:\n  %s\n', projectRoot);
fprintf('Step 3e input:\n  %s\n', step3eFile);

lin = load(step3eFile);

required = {'s','Cphi','Ki','Kx','commandDeg','stepTime','stopTime', ...
            'dt','t','ref','phi','metrics'};
missing = required(~isfield(lin, required));
if ~isempty(missing)
    error('F16:InvalidStep3e', ...
          'The selected file is missing: %s', strjoin(missing, ', '));
end

xu = lin.s.xu(:);
ix = [9 4 10 12];    % beta, phi, p, r in the nonlinear state vector

assert(numel(xu) >= 17, 'Expected at least 17 entries in the trim vector.');
assert(lin.s.fidelity == 1 && lin.s.vel_fps == 600 && lin.s.alt_ft == 10000, ...
       'Expected a HIFI Step 3e run at 10,000 ft and 600 ft/s.');
assert(lin.commandDeg == 5 && lin.stepTime == 1 && lin.stopTime == 30, ...
       'Expected a 5-degree step at 1 s and a simulation duration of 30 s.');

%% 3. Create a new output folder

if nargin < 3 || isempty(resultsRoot)
    resultsRoot = fullfile(projectRoot, 'figures', 'step3f');
end

if ~isfolder(resultsRoot)
    [ok, msg] = mkdir(resultsRoot);
    assert(ok, 'Could not create the Step 3f results folder: %s', msg);
end

resultsRoot = absoluteFolder(resultsRoot);
[~, runID] = fileparts(tempname(resultsRoot));
outDir = fullfile(resultsRoot, ['step3f_' runID]);

[ok, msg] = mkdir(outDir);
assert(ok, 'Could not create the Step 3f run folder: %s', msg);

%% 4. Load a working copy of the course model

mdl = 'F16_step3f_nonlinear_bank';
assert(~bdIsLoaded(mdl), ...
       'Save and close the open F16_step3f_nonlinear_bank model first.');

previousFolder = pwd;
previousPath = path;
pathCleanup = onCleanup(@() restorePaths(previousFolder, previousPath)); %#ok<NASGU>

addpath(pkg);
cd(pkg);   % nlplant reads the aerodynamic tables from this folder.

modelFile = fullfile(outDir, [mdl '.mdl']);
copyfile(sourceModel, modelFile);
load_system(modelFile);
modelCleanup = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

ws = get_param(mdl, 'ModelWorkspace');
assignin(ws, 'trim_state',       xu(1:12));
assignin(ws, 'trim_thrust',      xu(13));
assignin(ws, 'trim_control',     xu(14:16));
assignin(ws, 'dLEF',             xu(17));
assignin(ws, 'fi_flag_Simulink', 1);
assignin(ws, 'delta_T',          lin.dt);

for surface = {'Ele','Ail','Rud'}
    for k = 1:3
        assignin(ws, sprintf('Dis%s_%d', surface{1}, k), 0);
    end
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', num2str(lin.dt,17), ...
    'StartTime', '0', ...
    'StopTime', num2str(lin.stopTime,17), ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SimulationMode', 'normal');

%% 5. Initialize the leading-edge flap at its trim position

flap = [mdl '/Leading Edge Flap/' sprintf('LEF\nActuator')];
set_param(flap, 'LinkStatus', 'inactive');

flapIntegrator = find_system(flap, ...
    'LookUnderMasks', 'all', 'BlockType', 'Integrator');

assert(numel(flapIntegrator) == 1, ...
       'Unexpected leading-edge flap actuator structure.');

set_param(flapIntegrator{1}, 'InitialCondition', 'dLEF');

%% 6. Connect the controller increments to the aileron and rudder

pilotBlocks = find_system(mdl, ...
    'SearchDepth', 1, 'RegExp', 'on', 'Name', '^Pilot');

assert(numel(pilotBlocks) == 1, ...
       'Expected one top-level Pilot subsystem in F16Block.mdl.');

cockpit = pilotBlocks{1};
cp = get_param(cockpit, 'PortHandles');
assert(isempty(cp.Inport), 'The Pilot subsystem already has an input.');

add_block('built-in/Inport', [cockpit '/Roll control increments'], ...
    'Position', [20 460 55 480]);

add_block('simulink/Signal Routing/Demux', ...
    [cockpit '/Split roll increments'], ...
    'Outputs', '2', 'Position', [105 448 110 507]);

add_line(cockpit, 'Roll control increments/1', ...
         'Split roll increments/1', 'autorouting', 'on');

sums = {'Sum2','Sum3'};
disturbances = {'Aileron Disturbance','Rudder Disturbance'};
splitPorts = get_param([cockpit '/Split roll increments'], 'PortHandles');

for k = 1:2
    dp = get_param([cockpit '/' disturbances{k}], 'PortHandles');
    oldLine = get_param(dp.Outport, 'Line');
    assert(oldLine ~= -1, 'Missing connection for %s.', disturbances{k});

    dst = get_param(oldLine, 'DstPortHandle');
    assert(isscalar(dst) && ...
           strcmp(get_param(get_param(dst,'Parent'),'Name'), sums{k}), ...
           'Unexpected destination for %s.', disturbances{k});

    delete_line(oldLine);
    add_line(cockpit, splitPorts.Outport(k), dst, 'autorouting', 'on');

    term = [cockpit '/Unused ' disturbances{k}];
    add_block('built-in/Terminator', term);
    tp = get_param(term, 'PortHandles');
    add_line(cockpit, dp.Outport, tp.Inport, 'autorouting', 'on');
end

%% 7. Add the Step 3e controller and nonlinear state logger

stateBlock = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Integrator');
assert(numel(stateBlock) == 1, ...
       'Expected one top-level aircraft state integrator.');
ip = get_param(stateBlock{1}, 'PortHandles');

select = eye(12);
select = select(ix,:);

add_block('simulink/Math Operations/Gain', [mdl '/Select beta phi p r'], ...
    'Gain', mat2str(select), ...
    'Multiplication', 'Matrix(K*u)', ...
    'Position', [220 570 330 615]);

add_block('simulink/Math Operations/Bias', [mdl '/Subtract trim'], ...
    'Bias', mat2str(-xu(ix),17), ...
    'Position', [375 570 475 615]);

add_block('simulink/Sources/Step', [mdl '/Bank reference rad'], ...
    'Time', num2str(lin.stepTime,17), ...
    'Before', '0', ...
    'After', mat2str(deg2rad(lin.commandDeg),17), ...
    'Position', [400 485 465 520]);

add_block('simulink/Signal Routing/Mux', [mdl '/Roll inputs'], ...
    'Inputs', '2', 'Position', [520 495 525 596]);

add_block('simulink/Continuous/State-Space', [mdl '/Step 3e roll LQI'], ...
    'A', '0', ...
    'B', mat2str([1 -lin.Cphi],17), ...
    'C', mat2str(-lin.Ki,17), ...
    'D', mat2str([zeros(2,1) -lin.Kx],17), ...
    'X0', '0', ...
    'Position', [595 505 740 570]);

add_block('simulink/Sinks/To Workspace', [mdl '/Nonlinear state history'], ...
    'VariableName', 'stateLog', ...
    'SaveFormat', 'Timeseries', ...
    'SampleTime', '-1', ...
    'Decimation', '1', ...
    'MaxDataPoints', 'inf', ...
    'Position', [290 665 435 700]);

ph = get_param([mdl '/Select beta phi p r'], 'PortHandles');
add_line(mdl, ip.Outport, ph.Inport, 'autorouting', 'on');

ph = get_param([mdl '/Nonlinear state history'], 'PortHandles');
add_line(mdl, ip.Outport, ph.Inport, 'autorouting', 'on');

add_line(mdl, 'Select beta phi p r/1', 'Subtract trim/1', ...
         'autorouting', 'on');
add_line(mdl, 'Subtract trim/1', 'Roll inputs/2', ...
         'autorouting', 'on');
add_line(mdl, 'Bank reference rad/1', 'Roll inputs/1', ...
         'autorouting', 'on');
add_line(mdl, 'Roll inputs/1', 'Step 3e roll LQI/1', ...
         'autorouting', 'on');

cp = get_param(cockpit, 'PortHandles');
hp = get_param([mdl '/Step 3e roll LQI'], 'PortHandles');
add_line(mdl, hp.Outport, cp.Inport, 'autorouting', 'on');

save_system(mdl, modelFile);

%% 8. Simulate and extract bank angle and airspeed

o = sim(mdl);
t = o.stateLog.Time(:);
x = o.stateLog.Data;

assert(numel(t) == numel(lin.t) && max(abs(t - lin.t(:))) < 1e-8, ...
       'The Step 3e and Step 3f time grids differ.');

assert(isequal(size(x), [numel(t), 12]), ...
       'Expected an N-by-12 nonlinear state history.');

assert(all(isfinite(x(:))) && norm(x(1,:).' - xu(1:12), inf) < 1e-7, ...
       'The nonlinear states are nonfinite or the initial state differs from trim.');

bank   = rad2deg(x(:,4));
V      = x(:,7);
dV     = V - 600;
ref    = lin.ref(:);
linear = lin.phi(:);

[peak, iV] = max(abs(dV));
[bankGap, iB] = max(abs(bank - linear));

%% 9. Calculate tracking metrics

M = lin.metrics;
sel = t >= lin.stepTime;
tau = t(sel) - lin.stepTime;
y = bank(sel);
cmd = lin.commandDeg;

rise = crossAt(tau, y, 0.9*cmd) - crossAt(tau, y, 0.1*cmd);
os = 100 * max(0, max(y) - cmd) / cmd;

j = find(abs(y - cmd) > 0.02*cmd, 1, 'last');
if isempty(j)
    ts = 0;
elseif j == numel(y)
    ts = NaN;
else
    ts = tau(j+1);
end

ef = cmd - mean(bank(t >= lin.stopTime - 1));

metrics = table( ...
    {'Linear';'Nonlinear'}, ...
    [M.Rise_s; rise], ...
    [M.Overshoot_pct; os], ...
    [M.Settling2pct_s; ts], ...
    [M.Final1sError_deg; ef], ...
    [NaN; peak], ...
    'VariableNames', {'Plant','Rise_s','Overshoot_pct','Settling2pct_s', ...
                      'Final1sError_deg','MaxAbsSpeedDeviation_ft_s'});

%% 10. Save the numerical results

writetable(metrics, fullfile(outDir, 'tracking_metrics.csv'));

bankTable = table(t, ref, linear, bank, ...
    'VariableNames', {'Time_s','Command_deg','Linear_deg','Nonlinear_deg'});
writetable(bankTable, fullfile(outDir, 'bank_comparison.csv'));

speedTable = table(t, V, dV, ...
    'VariableNames', {'Time_s','Airspeed_ft_s','Deviation_ft_s'});
writetable(speedTable, fullfile(outDir, 'nonlinear_airspeed.csv'));

save(fullfile(outDir, 'step3f_results.mat'), ...
     't','x','bank','V','dV','lin','metrics','step3eFile');

disp(metrics);
fprintf('Peak |V-600| = %.9f ft/s at %.2f s. V = %.9f ft/s.\n', ...
        peak, t(iV), V(iV));
fprintf('Peak bank difference = %.9f deg at %.2f s.\n', bankGap, t(iB));
fprintf('Final nonlinear airspeed = %.9f ft/s.\n', V(end));

%% 11. Save the bank comparison and separate airspeed figure

f = figure('Visible','off', 'Color','w', 'Renderer','painters', ...
           'Position',[100 100 920 570]);
figureCleanup = onCleanup(@() close(f)); %#ok<NASGU>

subplot(2,1,1);
stairs(t, ref, 'k:', 'LineWidth', 1.6);
hold on;
plot(t, linear, 'Color', [0 .32 .65], 'LineWidth', 2);
plot(t, bank, '--', 'Color', [.82 .27 .08], 'LineWidth', 1.5);
grid on;
ylabel('Bank angle (deg)');
title('5-degree bank hold at 10,000 ft and 600 ft/s');
legend('Command','Linear (3e)','Nonlinear (3f)','Location','southeast');

subplot(2,1,2);
plot(t, bank-linear, 'Color', [.34 .21 .52], 'LineWidth', 1.4);
yline(0, ':');
grid on;
xlabel('Time (s)');
ylabel('Nonlinear - linear (deg)');

print(f, fullfile(outDir,'bank_comparison.png'), '-dpng', '-r160');

clf(f);
plot(t, V, 'Color', [0 .39 .5], 'LineWidth', 1.8);
hold on;
yline(600, 'k--');
plot(t(iV), V(iV), 'o', 'Color', [.8 .25 .08], ...
     'MarkerFaceColor', [.8 .25 .08]);
grid on;
xlabel('Time (s)');
ylabel('True airspeed (ft/s)');
title('Nonlinear airspeed during bank hold');
legend('Nonlinear airspeed', 'Trim speed', ...
       sprintf('Max. deviation %.4f ft/s at %.2f s', peak, t(iV)), ...
       'Location', 'best');

print(f, fullfile(outDir,'nonlinear_airspeed.png'), '-dpng', '-r160');

fprintf('\nStep 3f files saved in:\n  %s\n', outDir);
end

%% Local functions

function folder = absoluteFolder(folder)
    if ~isfolder(folder)
        error('F16:MissingFolder', 'Folder does not exist:\n%s', folder);
    end

    [ok, info] = fileattrib(folder);
    assert(ok, 'Could not resolve the folder path: %s', folder);
    folder = info.Name;
end

function tc = crossAt(t, y, level)
    k = find(y >= level, 1, 'first');

    if isempty(k)
        tc = NaN;
    elseif k == 1
        tc = t(1);
    else
        tc = t(k-1) + (level - y(k-1)) * ...
             (t(k) - t(k-1)) / (y(k) - y(k-1));
    end
end

function restorePaths(previousFolder, previousPath)
    cd(previousFolder);
    path(previousPath);
end