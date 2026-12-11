%% F16_step3_pitchSAS.m
% MECH 6091 F-16 project
% Step 3, part 1: longitudinal stability augmentation (pitch SAS).
%
% Input:  figures/step2d/step2d_results.mat
%         Required variables: A_lon, B_lon, n_alpha.
% Output: figures/step3_pitchSAS, or a temporary folder if the project
%         output folder is not writable.
%
% Sign convention: positive elevator command pitches the nose down.
% de_cmd = de_pilot + K_alpha*alpha + K_q*q.
% MATLAB root locus uses 1 + K*L(s) = 0, so plot L(s) = -G(s).
%
% Feedback units: alpha in deg, q in deg/s, and elevator in deg.

clear; clc; close all;

%% 0. Settings and file paths

% Leave empty for automatic search. If needed, enter the full MAT-file path.
inFileOverride = '';

w0_target   = 3.0;    % rad/s, target after closing the alpha loop
zeta_target = 0.70;   % target after closing the q loop
tau_servo   = 1/20.2; % s, elevator actuator time constant

% Script location: <project root>\control\longitudinal
scriptDir   = fileparts(mfilename('fullpath'));
controlDir  = fileparts(scriptDir);
projectRoot = fileparts(controlDir);

if ~isempty(inFileOverride)
    inFile = inFileOverride;
else
    % First check the expected Step 2d output in the project root.
    inFile = fullfile(projectRoot, 'figures', 'step2d', 'step2d_results.mat');

    if ~isfile(inFile)
        % Step 2d may have saved its results elsewhere in this project.
        matches = dir(fullfile(projectRoot, '**', 'step2d_results.mat'));
        matches = matches(~[matches.isdir]);

        if numel(matches) == 1
            inFile = fullfile(matches(1).folder, matches(1).name);
        else
            if isempty(matches)
                fprintf('No step2d_results.mat found under:\n  %s\n', projectRoot);
            else
                fprintf('Multiple Step 2d results found:\n');
                for i = 1:numel(matches)
                    fprintf('  %s\n', fullfile(matches(i).folder, matches(i).name));
                end
            end

            % Select the MAT-file for the trim condition used in this study.
            [fileName, folderName] = uigetfile('*.mat', ...
                'Select the Step 2d linearization results', ...
                [projectRoot filesep]);

            if isequal(fileName, 0)
                error(['No Step 2d MAT-file selected. If Step 2d has not ' ...
                       'completed, run F16_step2d_linearize.m first.']);
            end

            inFile = fullfile(folderName, fileName);
        end
    end
end

if ~isfile(inFile)
    error('Cannot open the specified Step 2d MAT-file:\n  %s', inFile);
end

fprintf('Step 2d input: %s\n', inFile);
S = load(inFile, 'A_lon', 'B_lon', 'n_alpha');

if ~all(isfield(S, {'A_lon', 'B_lon', 'n_alpha'}))
    error('The Step 2d MAT-file must contain A_lon, B_lon, and n_alpha.');
end

A_lon   = S.A_lon;
B_lon   = S.B_lon;
n_alpha = S.n_alpha;
r2d     = 180/pi;

% For the standard layout, step2d and step3_pitchSAS are siblings.
step2dDir = fileparts(inFile);
[~, inputFolderName] = fileparts(step2dDir);
if strcmpi(inputFolderName, 'step2d')
    figuresDir = fileparts(step2dDir);
else
    figuresDir = fullfile(scriptDir, 'figures');
end
preferredOutDir = fullfile(figuresDir, 'step3_pitchSAS');

%% 1. Plant: elevator servo and longitudinal aircraft
% Aircraft state order: [V (ft/s); alpha (rad); theta (rad); q (rad/s)].
% B_lon(:,2) is the elevator input in deg.

C_aq = [0 r2d 0 0;
        0 0   0 r2d];

air   = ss(A_lon, B_lon(:,2), C_aq, zeros(2,1));
servo = ss(tf(1, [tau_servo 1]));
G     = air * servo;

G.InputName  = {'de_cmd'};
G.OutputName = {'alpha_deg', 'q_degps'};

fprintf('\n===== OPEN LOOP (aircraft + servo) =====\n');
ev0 = eig(G.A);
sp0 = shortPeriod(ev0);
fprintf('Short period: w0 = %.3f rad/s, zeta = %.3f, CAP = %.3f\n', ...
        abs(sp0), zetaOf(sp0), abs(sp0)^2/n_alpha);

%% 2. Loop 1: alpha feedback to raise short-period natural frequency

G_alpha = G(1,1);
Ka = fzero(@(k) abs(shortPeriod(closedLoopPoles(G, [k 0]))) ...
                - w0_target, [0.01 2]);

A1  = G.A + G.B*[Ka 0]*G.C;
p1  = eig(A1);
sp1 = shortPeriod(p1);

fprintf('\n===== LOOP 1: alpha feedback =====\n');
fprintf('K_alpha = %.3f deg/deg -> w0_sp = %.3f rad/s, zeta_sp = %.3f\n', ...
        Ka, abs(sp1), zetaOf(sp1));

f1 = figure('Name', 'Root locus alpha loop');
rlocus(-G_alpha);
hold on;
plot(real(p1), imag(p1), 'ks', 'MarkerSize', 9, 'LineWidth', 1.5);
xlim([-6 1]);
ylim([-5 5]);
grid on;
title(sprintf('Loop 1: \\alpha feedback, K_\\alpha = %.3f (squares)', Ka));

%% 3. Loop 2: q feedback to set short-period damping

G1   = ss(A1, G.B, G.C, G.D);
G1_q = G1(2,1);

Kq = fzero(@(k) zetaOf(shortPeriod(closedLoopPoles(G, [Ka k]))) ...
                - zeta_target, [0 0.5]);

A2  = G.A + G.B*[Ka Kq]*G.C;
ev2 = eig(A2);
sp2 = shortPeriod(ev2);

fprintf('\n===== LOOP 2: q feedback =====\n');
fprintf('K_q = %.3f deg/(deg/s) -> w0_sp = %.3f rad/s, zeta_sp = %.3f\n', ...
        Kq, abs(sp2), zetaOf(sp2));

f2 = figure('Name', 'Root locus q loop');
rlocus(-G1_q);
hold on;
plot(real(ev2), imag(ev2), 'ks', 'MarkerSize', 9, 'LineWidth', 1.5);
xlim([-6 1]);
ylim([-5 5]);
grid on;
title(sprintf('Loop 2: q feedback, K_q = %.3f (squares)', Kq));

%% 4. Modes and flying-quality criteria: before and after

ph0 = phugoid(ev0);
ph2 = phugoid(ev2);

fprintf('\n===== MODES (lambda = xi +/- j eta) =====\n');
fprintf('%-14s %-36s %-36s\n', 'Mode', 'Bare aircraft', 'With pitch SAS');
fprintf('%-14s %-36s %-36s\n', 'Short period', poleStr(sp0), poleStr(sp2));
fprintf('%-14s %-36s %-36s\n', 'Phugoid', poleStr(ph0), poleStr(ph2));

CAP0 = abs(sp0)^2/n_alpha;
CAP2 = abs(sp2)^2/n_alpha;

fprintf('\n===== FLYING QUALITIES (Level 1, Class IV) =====\n');
fprintf('%-26s %8s %8s %12s %12s\n', ...
        'Criterion', 'Bare', 'SAS', 'A bare/SAS', 'B bare/SAS');

fqRow('Short-period zeta', zetaOf(sp0), zetaOf(sp2), ...
      @(z) z >= 0.35 && z <= 1.3, @(z) z >= 0.30 && z <= 2.0);
fqRow('CAP (1/s^2 per g)', CAP0, CAP2, ...
      @(c) c >= 0.28 && c <= 3.6, @(c) c >= 0.085 && c <= 3.6);
fqRow('Phugoid zeta', zetaOf(ph0), zetaOf(ph2), ...
      @(z) z > 0.04, @(z) z > 0.04);

%% 5. Linear responses to a -1 deg pilot elevator step

sysBare = ss(G.A, G.B, G.C, G.D);
sysSAS  = ss(A2, G.B, G.C, G.D);
t       = linspace(0, 10, 2001).';
dePilot = -ones(size(t));

yB = lsim(sysBare, dePilot, t);
yS = lsim(sysSAS, dePilot, t);

f3 = figure('Name', 'Step bare vs SAS');

subplot(2,1,1);
plot(t, yB(:,1), t, yS(:,1), 'LineWidth', 1.2);
grid on;
ylabel('\Delta\alpha (deg)');
legend('Bare aircraft', 'With pitch SAS', 'Location', 'best');
title('Response to a -1 deg elevator step (nose-up), linear model');

subplot(2,1,2);
plot(t, yB(:,2), t, yS(:,2), 'LineWidth', 1.2);
grid on;
ylabel('\Deltaq (deg/s)');
xlabel('Time (s)');

% Normalize by the response at the end of the 10 s simulation.
alphaEndBare = yB(end,1);
alphaEndSAS  = yS(end,1);
f4 = figure('Name', 'Normalized alpha response');

plot(t, yB(:,1)/alphaEndBare, t, yS(:,1)/alphaEndSAS, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('\Delta\alpha / \Delta\alpha(10 s)');
legend('Bare aircraft', 'With pitch SAS', 'Location', 'best');
title('Angle-of-attack response shape (normalized at 10 s)');

%% 6. Save figures and results

outDir = selectOutputFolder(preferredOutDir);

figs = [f1 f2 f3 f4];
for k = 1:numel(figs)
    base = ['step3_pitchSAS_' strrep(figs(k).Name, ' ', '_')];
    exportgraphics(figs(k), fullfile(outDir, [base '.png']), ...
                   'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [base '.fig']));
end

save(fullfile(outDir, 'step3_pitchSAS_results.mat'), ...
     'Ka', 'Kq', 'A2', 'G', 'sysSAS', 'sp0', 'sp2', 'ph0', 'ph2', ...
     'CAP0', 'CAP2', 'w0_target', 'zeta_target');

fprintf('\nSaved figures and step3_pitchSAS_results.mat to:\n  %s\n', outDir);

%% Local functions

function outDir = selectOutputFolder(preferredDir)
    [ok, reason] = ensureWritableFolder(preferredDir);
    if ok
        outDir = preferredDir;
        return;
    end

    outDir = fullfile(tempname(tempdir), 'step3_pitchSAS');
    [ok, fallbackReason] = ensureWritableFolder(outDir);
    if ~ok
        error(['Unable to save the Step 3 outputs.\n' ...
               'Project folder: %s\n  %s\n' ...
               'Temporary folder: %s\n  %s'], ...
              preferredDir, reason, outDir, fallbackReason);
    end

    warning('F16:OutputFolderFallback', ...
            ['Cannot write to the project output folder:\n  %s\n  %s\n' ...
             'Saving to:\n  %s'], preferredDir, reason, outDir);
end

function [ok, reason] = ensureWritableFolder(folder)
    reason = '';
    if ~isfolder(folder)
        [ok, reason] = mkdir(folder);
        if ~ok
            return;
        end
    end

    % A directory can exist while still denying permission to create files.
    testFile = [tempname(folder) '.tmp'];
    [fid, reason] = fopen(testFile, 'w');
    ok = fid >= 0;
    if ok
        fclose(fid);
        delete(testFile);
    end
end

function poles = closedLoopPoles(G, K)
    poles = eig(G.A + G.B*K*G.C);
end

function p = shortPeriod(poles)
    candidates = poles(imag(poles) > 1e-6 & ...
                       abs(poles) > 0.5 & abs(poles) < 15);
    if isempty(candidates)
        p = NaN;
    else
        [~, index] = max(abs(candidates));
        p = candidates(index);
    end
end

function p = phugoid(poles)
    candidates = poles(imag(poles) > 1e-6);
    if isempty(candidates)
        p = NaN;
    else
        [~, index] = min(abs(candidates));
        p = candidates(index);
    end
end

function z = zetaOf(p)
    z = -real(p)/abs(p);
end

function s = poleStr(p)
    s = sprintf('%.3f +/- j%.3f (w0 %.3f, zeta %.3f)', ...
                real(p), imag(p), abs(p), zetaOf(p));
end

function fqRow(name, v0, v2, okA, okB)
    status = {'FAIL', 'PASS'};
    fprintf('%-26s %8.3f %8.3f %6s/%-5s %6s/%-5s\n', ...
            name, v0, v2, status{okA(v0)+1}, status{okA(v2)+1}, ...
            status{okB(v0)+1}, status{okB(v2)+1});
end