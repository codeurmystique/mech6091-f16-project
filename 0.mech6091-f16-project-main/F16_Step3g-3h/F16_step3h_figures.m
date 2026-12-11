function F16_step3h_figures(runDir)
% F16_step3h_figures
% Generate the two Step 3h report figures from saved simulation histories.
%
% Usage:
%   F16_step3h_figures(out3h)
%   F16_step3h_figures()
%
% runDir is the folder containing step3h_histories.mat.
% With no argument, the function searches figures/step3h in the project.
% If several runs exist, it asks which run to plot.

%% 1. Locate the saved histories

if nargin < 1 || isempty(runDir)
    historyFile = chooseHistoryFile();
else
    historyFile = fullfile(runDir, 'step3h_histories.mat');

    if ~isfile(historyFile)
        error('F16:MissingHistories', ...
            ['Cannot find:\n  %s\n' ...
             'Pass the run folder returned by F16_step3gh, ' ...
             'or call F16_step3h_figures() to select the file.'], ...
            historyFile);
    end
end

% Resolve the absolute path so the printed output location is unambiguous.
[ok, info] = fileattrib(historyFile);
assert(ok, 'Could not resolve the histories file: %s', historyFile);

historyFile = info.Name;
runDir = fileparts(historyFile);

fprintf('Reading Step 3h histories from:\n  %s\n', historyFile);

s = load(historyFile, 't', 'logData', 'metrics');

if ~all(isfield(s, {'t','logData','metrics'}))
    error('F16:InvalidHistoryFile', ...
          'The MAT-file must contain t, logData, and metrics.');
end

t = s.t(:);
d = s.logData;
m = s.metrics;

assert(isstruct(d) && ~isempty(d) && ...
       all(isfield(d, {'amp','seed','filter','phi','cmd','V'})), ...
       'logData is missing one or more required history fields.');

assert(istable(m) && all(ismember( ...
       {'Step_deg','Seed','Filter','LinearGap_deg'}, ...
       m.Properties.VariableNames)), ...
       'The metrics table is missing one or more required columns.');

%% 2. Select the three 5-degree cases for the noise comparison

% All three cases use the same bank command. The noisy cases also use
% the same noise realization, so only the filter setting changes.
noiseCases = [
    findCase(d, 5,   0, 0)
    findCase(d, 5, 101, 0)
    findCase(d, 5, 101, 1)
];

caseLabels = {
    'Noise-free, unfiltered'
    'Noisy, unfiltered'
    'Noisy, filtered'
};

colors = [
    0.20  0.30  0.40
    0.78  0.30  0.08
    0.00  0.40  0.55
];

bankWindow = (t >= 10 & t <= 15);
ailWindow  = (t >= 12 & t <= 12.6);

assert(nnz(bankWindow) >= 2 && nnz(ailWindow) >= 2, ...
       'The saved time vector does not cover the requested plot windows.');

%% 3. Figure 1: effect of measurement noise and filtering

fig = figure('Name', 'Step 3h report figures', ...
             'Visible', 'off', ...
             'Renderer', 'painters', ...
             'Color', 'w', ...
             'Position', [50 50 900 570]);

figureCleanup = onCleanup(@() close(fig)); %#ok<NASGU>

layout = tiledlayout(fig, 2, 1, ...
                     'TileSpacing', 'compact', 'Padding', 'compact');

axBank = nexttile(layout);
hold(axBank, 'on');

for k = 1:numel(noiseCases)
    j = noiseCases(k);
    bank = d(j).phi(:);

    assert(numel(bank) == numel(t), ...
           'Bank history length differs from the time vector for case %d.', j);

    plot(axBank, t(bankWindow), bank(bankWindow) - 5, ...
         'Color', colors(k,:), 'LineWidth', 1.1);
end

grid(axBank, 'on');
xlim(axBank, [10 15]);
xlabel(axBank, 'Time (s)');
ylabel(axBank, 'True bank minus command (deg)');
title(axBank, '5 deg bank hold after settling: noise seed 101');
legend(axBank, caseLabels, 'Location', 'best');

axAil = nexttile(layout);
hold(axAil, 'on');

for k = 1:numel(noiseCases)
    j = noiseCases(k);

    assert(size(d(j).cmd,1) == numel(t) && size(d(j).cmd,2) >= 1, ...
           'Invalid aileron command history for case %d.', j);

    plot(axAil, t(ailWindow), d(j).cmd(ailWindow,1), ...
         'Color', colors(k,:), 'LineWidth', 1.2);
end

grid(axAil, 'on');
xlim(axAil, [12 12.6]);
xlabel(axAil, 'Time (s)');
ylabel(axAil, 'Aileron command from trim (deg)');
title(axAil, 'Aileron command over a 0.6 s interval');

savefig(fig, fullfile(runDir, 'measurement_noise.fig'));
print(fig, fullfile(runDir, 'measurement_noise.png'), '-dpng', '-r180');

%% 4. Figure 2: noise-free nonlinear command sweep

% Use the same ascending command order in both panels.
angles = [2.5 5 10];
sweepCases = zeros(size(angles));
peakGap = zeros(size(angles));

for k = 1:numel(angles)
    sweepCases(k) = findCase(d, angles(k), 0, 0);

    row = (m.Step_deg == angles(k) & m.Seed == 0 & m.Filter == 0);
    assert(nnz(row) == 1, ...
           'Expected one noise-free, unfiltered metrics row for %g deg.', ...
           angles(k));

    peakGap(k) = m.LinearGap_deg(row);
end

clf(fig);
layout = tiledlayout(fig, 2, 1, ...
                     'TileSpacing', 'compact', 'Padding', 'compact');

axSpeed = nexttile(layout);
hold(axSpeed, 'on');

for k = 1:numel(angles)
    j = sweepCases(k);
    speed = d(j).V(:);

    assert(numel(speed) == numel(t), ...
           'Airspeed history length differs from the time vector for case %d.', j);

    plot(axSpeed, t, speed - 600, ...
         'Color', colors(k,:), 'LineWidth', 1.5, ...
         'DisplayName', sprintf('%g deg', angles(k)));
end

grid(axSpeed, 'on');
xlabel(axSpeed, 'Time (s)');
ylabel(axSpeed, 'Airspeed departure (ft/s)');
title(axSpeed, 'Nonlinear airspeed with thrust and elevator held at trim');
legend(axSpeed, 'show', 'Location', 'best');

axGap = nexttile(layout);
plot(axGap, angles, peakGap, 'o-', ...
     'Color', colors(3,:), ...
     'MarkerFaceColor', colors(3,:), ...
     'LineWidth', 1.6);

grid(axGap, 'on');
xticks(axGap, angles);
xlim(axGap, [1 11]);
xlabel(axGap, 'Bank command amplitude (deg)');
ylabel(axGap, 'Peak bank difference (deg)');
title(axGap, 'Nonlinear versus scaled linear bank response after command onset');

savefig(fig, fullfile(runDir, 'nonlinear_command_sweep.fig'));
print(fig, fullfile(runDir, 'nonlinear_command_sweep.png'), '-dpng', '-r180');

fprintf('\nSaved both report figures as PNG and editable FIG files in:\n');
fprintf('  %s\n', runDir);

end

%% Local functions

function idx = findCase(histories, amplitude, seed, filterFlag)
% Identify one run by its command, seed, and filter setting.

match = [histories.amp] == amplitude & ...
        [histories.seed] == seed & ...
        [histories.filter] == filterFlag;

idx = find(match);

if numel(idx) ~= 1
    error('F16:CaseSelection', ...
          ['Expected exactly one run for command %g deg, seed %d, ' ...
           'filter %d. Found %d.'], ...
          amplitude, seed, filterFlag, numel(idx));
end
end

function historyFile = chooseHistoryFile()
% Search upward from this function for the project's figures/step3h folder.

folder = fileparts(mfilename('fullpath'));
startFolder = folder;

while true
    resultsRoot = fullfile(folder, 'figures', 'step3h');

    if isfolder(resultsRoot)
        startFolder = resultsRoot;
        files = dir(fullfile(resultsRoot, '**', 'step3h_histories.mat'));
        files = files(~[files.isdir]);

        if numel(files) == 1
            historyFile = fullfile(files(1).folder, files(1).name);
            return;
        elseif numel(files) > 1
            paths = fullfile({files.folder}, {files.name});

            [idx, selected] = listdlg( ...
                'Name', 'Select Step 3h run', ...
                'PromptString', 'Select the saved histories to plot:', ...
                'ListString', paths, ...
                'SelectionMode', 'single', ...
                'ListSize', [850 230]);

            if ~selected
                error('F16:NoRunSelected', 'No Step 3h run was selected.');
            end

            historyFile = paths{idx};
            return;
        end

        break;
    end

    parent = fileparts(folder);
    if isempty(parent) || strcmp(parent, folder)
        break;
    end
    folder = parent;
end

% Also supports runs saved under a custom resultsRoot.
[name, location] = uigetfile( ...
    {'step3h_histories.mat', 'Step 3h histories (step3h_histories.mat)'}, ...
    'Select the saved Step 3h histories file', ...
    [startFolder filesep]);

if isequal(name, 0)
    error('F16:NoHistoryFile', 'No Step 3h histories file was selected.');
end

historyFile = fullfile(location, name);
end