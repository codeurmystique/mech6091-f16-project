function outDir = F16_step3gh(projectRoot, baselineDir, resultsRoot)
% F16_step3gh
% MECH 6091 - Step 3g/3h nonlinear command and measurement-noise tests.
%
% Examples:
%   out3h = F16_step3gh();
%   out3h = F16_step3gh([], out3f);
%   out3h = F16_step3gh(projectRoot, out3f);
%   out3h = F16_step3gh(projectRoot, out3f, resultsRoot);
%
% The baseline folder must contain both:
%   step3f_results.mat
%   F16_step3f_nonlinear_bank.mdl

%% 1. Resolve the project root before using it

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(mfilename('fullpath'));

    while ~isfile(fullfile(projectRoot, 'course_model', 'F16Block.mdl'))
        parent = fileparts(projectRoot);

        if isempty(parent) || strcmp(parent, projectRoot)
            error('F16:ProjectRootNotFound', ...
                ['Could not find course_model/F16Block.mdl above ' ...
                 'F16_step3gh.m.\nSave the function inside the project ' ...
                 'or pass the project folder as argument 1.']);
        end

        projectRoot = parent;
    end
end

projectRoot = absoluteFolder(projectRoot);
pkg = fullfile(projectRoot, 'course_model');

assert(isfile(fullfile(pkg, 'F16Block.mdl')), ...
       'Could not find course_model/F16Block.mdl in:\n%s', projectRoot);

%% 2. Resolve the completed Step 3f baseline

baselineModelName = 'F16_step3f_nonlinear_bank.mdl';

if nargin < 2 || isempty(baselineDir)
    baselineDir = chooseBaseline(projectRoot, baselineModelName);
end

% Resolve all paths before changing the current folder to course_model.
baselineDir = absoluteFolder(baselineDir);
baselineMat = fullfile(baselineDir, 'step3f_results.mat');
baselineModel = fullfile(baselineDir, baselineModelName);

assert(isfile(baselineMat), 'Missing Step 3f result:\n%s', baselineMat);
assert(isfile(baselineModel), 'Missing Step 3f model:\n%s', baselineModel);

base = load(baselineMat, 'lin', 't', 'bank', 'V');
assert(all(isfield(base, {'lin','t','bank','V'})), ...
       'The Step 3f MAT-file must contain lin, t, bank, and V.');

lin = base.lin;
dt = lin.dt;
t = base.t(:);

assert(lin.commandDeg == 5 && lin.s.fidelity == 1 && ...
       lin.s.alt_ft == 10000 && lin.s.vel_fps == 600 && ...
       lin.stopTime == 30 && abs(dt - 0.01) < 1e-12, ...
       ['Expected the Step 3f HIFI baseline at 10,000 ft and 600 ft/s, ' ...
        'with a 5-degree command, 30 s duration, and 0.01 s step.']);

assert(numel(base.bank) == numel(t) && numel(base.V) == numel(t), ...
       'The saved Step 3f bank, airspeed, and time histories differ in length.');

assert(numel(lin.t) == numel(t) && numel(lin.phi) == numel(t) && ...
       max(abs(lin.t(:) - t)) < 1e-8, ...
       'The saved Step 3e and Step 3f time histories do not match.');

fprintf('Project folder:\n  %s\n', projectRoot);
fprintf('Step 3f baseline:\n  %s\n', baselineDir);

%% 3. Create the output folder

if nargin < 3 || isempty(resultsRoot)
    resultsRoot = fullfile(projectRoot, 'figures', 'step3h');
end

if ~isfolder(resultsRoot)
    [ok, msg] = mkdir(resultsRoot);
    assert(ok, 'Could not create the results folder: %s', msg);
end

resultsRoot = absoluteFolder(resultsRoot);

mdl = 'F16_step3h_measurement_test';
assert(~bdIsLoaded(mdl), ...
       'Save and close the open F16_step3h_measurement_test model first.');

outDir = tempname(resultsRoot);
[ok, msg] = mkdir(outDir);
assert(ok, 'Could not create the run folder: %s', msg);

%% 4. Load a working copy of the Step 3f model

previousFolder = pwd;
previousPath = path;
pathCleanup = onCleanup(@() restorePaths(previousFolder, previousPath)); %#ok<NASGU>

addpath(pkg);
cd(pkg);   % The course nonlinear plant reads its aerodynamic tables here.

modelFile = fullfile(outDir, [mdl '.mdl']);
copyfile(baselineModel, modelFile);
load_system(modelFile);
modelCleanup = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

block = @(name) [mdl '/' name];

%% 5. Add sensor noise and the optional measurement filter

% Step 3f feeds the four trim-relative measurements directly to Roll inputs.
% Insert the noise and filter blocks into that connection.
delete_line(mdl, 'Subtract trim/1', 'Roll inputs/2');

add_block('simulink/Sources/From Workspace', block('Sensor noise'), ...
    'VariableName', 'sensorNoise', ...
    'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', num2str(dt,17), ...
    'Position', [320 750 425 780]);

add_block('simulink/Math Operations/Sum', block('Noisy measurement'), ...
    'Inputs', '++', ...
    'Position', [480 730 510 765]);

% Four independent continuous filters: H(s) = 1/(tauFilter*s + 1).
tauFilter = 0.05;
nf = eye(4)/tauFilter;

add_block('simulink/Continuous/State-Space', block('Measurement filter'), ...
    'A', mat2str(-nf,17), ...
    'B', mat2str(nf,17), ...
    'C', 'eye(4)', ...
    'D', 'zeros(4)', ...
    'X0', '0', ...
    'Position', [550 695 680 732]);

add_block('simulink/Sources/Constant', block('Use filter'), ...
    'Value', 'useFilter', ...
    'Position', [550 750 630 780]);

add_block('simulink/Signal Routing/Switch', ...
    block('Measurement selection'), ...
    'Criteria', 'u2 >= Threshold', ...
    'Threshold', '0.5', ...
    'Position', [720 715 760 795]);

edges = {
    'Subtract trim/1',         'Noisy measurement/1';
    'Sensor noise/1',          'Noisy measurement/2';
    'Noisy measurement/1',     'Measurement filter/1';
    'Measurement filter/1',    'Measurement selection/1';
    'Use filter/1',            'Measurement selection/2';
    'Noisy measurement/1',     'Measurement selection/3';
    'Measurement selection/1', 'Roll inputs/2'
};

for edgeIndex = 1:size(edges,1)
    add_line(mdl, edges{edgeIndex,1}, edges{edgeIndex,2}, ...
             'autorouting', 'on');
end

%% 6. Add logging and initialize the model workspace

addLog(mdl, block('Step 3e roll LQI'), 'cmdLog', [830 580 915 610]);

pilotBlocks = find_system(mdl, 'SearchDepth', 1, ...
                          'RegExp', 'on', 'Name', '^Pilot');

assert(numel(pilotBlocks) == 1, ...
       'Expected exactly one top-level Pilot subsystem in the Step 3f model.');

addLog(mdl, pilotBlocks{1}, 'appliedLog', [840 630 930 665]);

ws = get_param(mdl, 'ModelWorkspace');

zeroNoise = zeros(numel(t),4);
assignin(ws, 'sensorNoise', [t zeroNoise]);
assignin(ws, 'useFilter', 0);
assignin(ws, 'stepDeg', 5);

set_param(block('Bank reference rad'), 'After', 'stepDeg*pi/180');
save_system(mdl, modelFile);

%% 7. Run the command and measurement-noise experiments

% Measurement order: [beta, phi, p, r].
% Standard deviations are in [deg, deg, deg/s, deg/s].
sigma = [0.05 0.10 0.20 0.20];
seeds = 101:105;

metricNames = {'Step_deg','Seed','Filter','Rise_s','Overshoot_pct', ...
               'Settling_s','BankRMSE_deg','AilCmdTV_deg_s', ...
               'RudCmdTV_deg_s','LinearGap_deg','MaxSpeedDev_ft_s', ...
               'PeakAil_deg','PeakRud_deg','PeakAilRate_deg_s', ...
               'PeakRudRate_deg_s'};

metricRows = zeros(0, numel(metricNames));
logData = struct([]);

originalRng = rng;
rngCleanup = onCleanup(@() rng(originalRng)); %#ok<NASGU>

% Three noise-free, unfiltered command cases. The 5 deg run goes first
% so the Step 3f reproduction check occurs before the other experiments.
for amplitude = [5 2.5 10]
    runCase(amplitude, 0, 0, zeroNoise);
end

% Noise-free filtered case: isolates the effect of filter dynamics.
runCase(5, 0, 1, zeroNoise);

% Each pair uses exactly the same noise samples.
for seedValue = seeds
    rng(seedValue, 'twister');
    noiseSamples = randn(numel(t),4) .* deg2rad(sigma);

    runCase(5, seedValue, 0, noiseSamples);
    runCase(5, seedValue, 1, noiseSamples);
end

%% 8. Save metrics and per-run histories

metrics = array2table(metricRows, 'VariableNames', metricNames);

save(fullfile(outDir, 'step3h_histories.mat'), ...
     'logData','t','metrics','seeds','sigma','tauFilter','baselineDir');

writetable(metrics, fullfile(outDir, 'step3h_metrics.csv'));
disp(metrics);

for historyIndex = 1:numel(logData)
    history = logData(historyIndex);

    T = table(t, history.ref, history.phi, history.V, ...
              history.cmd(:,1), history.cmd(:,2), ...
              history.applied(:,1), history.applied(:,2), ...
        'VariableNames', {'Time_s','Command_deg','TrueBank_deg', ...
                          'Speed_ft_s','AilCmdFromTrim_deg', ...
                          'RudCmdFromTrim_deg','AilApplied_deg', ...
                          'RudApplied_deg'});

    fileName = sprintf('step%g_seed%d_filter%d.csv', ...
                       history.amp, history.seed, history.filter);
    writetable(T, fullfile(outDir, fileName));
end

fprintf('\nCompleted %d simulations.\n', height(metrics));
fprintf('Step 3g/3h outputs saved in:\n  %s\n', outDir);

%% Nested function: simulate one case and collect its metrics

    function runCase(amp, seed, filterFlag, noise)
        fprintf('Run %2d/14: bank = %g deg, seed = %d, filter = %d\n', ...
                size(metricRows,1)+1, amp, seed, filterFlag);

        assignin(ws, 'stepDeg', amp);
        assignin(ws, 'sensorNoise', [t noise]);
        assignin(ws, 'useFilter', filterFlag);

        simOut = sim(mdl);

        stateLog = simOut.get('stateLog');
        cmdLog = simOut.get('cmdLog');
        appliedLog = simOut.get('appliedLog');

        checkTimeGrid(stateLog.Time, t, 'stateLog');
        checkTimeGrid(cmdLog.Time, t, 'cmdLog');
        checkTimeGrid(appliedLog.Time, t, 'appliedLog');

        state = stateLog.Data;
        cmd = cmdLog.Data;
        pilotOutput = appliedLog.Data;

        assert(ismatrix(state) && size(state,1) == numel(t) && ...
               size(state,2) >= 7, 'Unexpected nonlinear state-log size.');
        assert(isequal(size(cmd), [numel(t), 2]), ...
               'Expected an N-by-2 controller command history.');
        assert(ismatrix(pilotOutput) && size(pilotOutput,1) == numel(t) && ...
               size(pilotOutput,2) >= 4, ...
               'Expected at least four columns in the Pilot output.');

        % Course Pilot output columns 3 and 4: aileron and rudder.
        applied = pilotOutput(:,3:4);
        assert(all(isfinite([state(:); cmd(:); applied(:)])), ...
               'A simulation history contains nonfinite values.');

        phi = rad2deg(state(:,4));
        V = state(:,7);

        % Reproduce the selected Step 3f baseline before interpreting
        % changes due to command amplitude, noise, or filtering.
        if amp == 5 && seed == 0 && filterFlag == 0
            bankDifference = max(abs(phi - base.bank(:)));
            speedDifference = max(abs(V - base.V(:)));

            fprintf('  Baseline bank difference:     %.6g deg\n', ...
                    bankDifference);
            fprintf('  Baseline airspeed difference: %.6g ft/s\n', ...
                    speedDifference);

            assert(bankDifference < 1e-5 && speedDifference < 1e-5, ...
                   'The noise-free, unfiltered run failed the Step 3f check.');
        end

        active = t >= lin.stepTime;
        timeAfterStep = t(active) - lin.stepTime;
        bankAfterStep = phi(active);
        ref = amp * double(active);

        t10 = crossAt(timeAfterStep, bankAfterStep, 0.1*amp);
        t90 = crossAt(timeAfterStep, bankAfterStep, 0.9*amp);
        rise = t90 - t10;
        overshoot = 100 * max(0, max(bankAfterStep) - amp) / amp;

        lastOutside = find(abs(bankAfterStep-amp) > 0.02*amp, 1, 'last');
        if isempty(lastOutside)
            settling = 0;
        elseif lastOutside == numel(bankAfterStep)
            settling = NaN;
        else
            settling = timeAfterStep(lastOutside+1);
        end

        % Evaluate tracking RMSE and command activity over t = 10 to 30 s.
        late = t >= 10;
        lateTime = t(late);
        cmdTV = sum(abs(diff(cmd(late,:),1,1)),1) / ...
                (lateTime(end)-lateTime(1));
        bankRMSE = sqrt(mean((phi(late)-amp).^2));

        linearBank = lin.phi(:) * (amp/lin.commandDeg);
        linearGap = max(abs(bankAfterStep-linearBank(active)));

        maxSpeedDeviation = max(abs(V-600));
        peakSurface = max(abs(applied),[],1);
        peakRate = max(abs(diff(applied,1,1)/dt),[],1);

        metricRows(end+1,:) = [amp, seed, filterFlag, rise, overshoot, ...
            settling, bankRMSE, cmdTV(1), cmdTV(2), linearGap, ...
            maxSpeedDeviation, peakSurface(1), peakSurface(2), ...
            peakRate(1), peakRate(2)];

        record = struct('amp',amp, 'seed',seed, 'filter',filterFlag, ...
                        'ref',ref, 'phi',phi, 'V',V, ...
                        'cmd',cmd, 'applied',applied);

        if isempty(logData)
            logData = record;
        else
            logData(end+1) = record;
        end
    end
end

%% Local functions

function folder = chooseBaseline(projectRoot, modelName)
    searchRoot = fullfile(projectRoot, 'figures', 'step3f');
    files = dir(fullfile(searchRoot, '**', 'step3f_results.mat'));
    files = files(~[files.isdir]);

    % Exclude incomplete runs that contain a MAT-file without the model.
    folders = {files.folder};
    complete = cellfun(@(p) isfile(fullfile(p, modelName)), folders);
    folders = folders(complete);

    if numel(folders) == 1
        folder = folders{1};
        return;
    end

    if numel(folders) > 1
        [idx, selected] = listdlg( ...
            'Name', 'Select Step 3f baseline', ...
            'PromptString', 'Select the completed Step 3f run to reproduce:', ...
            'SelectionMode', 'single', ...
            'ListString', folders, ...
            'ListSize', [850 230]);

        if ~selected
            error('F16:NoBaselineSelected', 'No Step 3f baseline selected.');
        end

        folder = folders{idx};
        return;
    end

    fprintf('No complete Step 3f run found under:\n  %s\n', searchRoot);

    folder = uigetdir(projectRoot, ...
        'Select the run folder containing step3f_results.mat and the .mdl file');

    if isequal(folder, 0)
        error('F16:MissingBaseline', ...
              ['A completed Step 3f run is required. You can also pass ' ...
               'its folder directly with F16_step3gh([], out3f).']);
    end
end

function folder = absoluteFolder(folder)
    assert(isfolder(folder), 'Folder does not exist:\n%s', folder);
    [ok, info] = fileattrib(folder);
    assert(ok && isscalar(info), 'Could not resolve folder:\n%s', folder);
    folder = info.Name;
end

function addLog(mdl, sourceBlock, logName, pos)
    destBlock = [mdl '/' logName];

    add_block('simulink/Sinks/To Workspace', destBlock, ...
        'VariableName', logName, ...
        'SaveFormat', 'Timeseries', ...
        'Decimation', '1', ...
        'MaxDataPoints', 'inf', ...
        'SampleTime', '-1', ...
        'Position', pos);

    src = get_param(sourceBlock, 'PortHandles');
    dst = get_param(destBlock, 'PortHandles');
    add_line(mdl, src.Outport(1), dst.Inport(1), 'autorouting', 'on');
end

function checkTimeGrid(loggedTime, expectedTime, signalName)
    loggedTime = loggedTime(:);
    assert(numel(loggedTime) == numel(expectedTime) && ...
           max(abs(loggedTime-expectedTime)) < 1e-8, ...
           'Time grid for %s differs from the Step 3f baseline.', signalName);
end

function tc = crossAt(t, y, level)
    j = find(y >= level, 1, 'first');

    if isempty(j)
        tc = NaN;
    elseif j == 1
        tc = t(1);
    else
        tc = t(j-1) + (level-y(j-1)) * ...
             (t(j)-t(j-1)) / (y(j)-y(j-1));
    end
end

function restorePaths(previousFolder, previousPath)
    cd(previousFolder);
    path(previousPath);
end