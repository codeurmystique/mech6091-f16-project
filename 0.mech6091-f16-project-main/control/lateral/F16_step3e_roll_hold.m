function outDir = F16_step3e_roll_hold(projectRoot, resultsRoot)
% F16_step3e_roll_hold
% MECH 6091 Step 3e: +5 degree bank-angle hold on the linear F-16.
%
% Example:
%   out3e = F16_step3e_roll_hold();
%
% Input:
%   <project root>/figures/step2d/step2d_results.mat
%
% Outputs in a new folder under figures/step3e:
%   F16_step3e_linear_roll.slx
%   step3e_roll_hold.mat
%   tracking_metrics.csv
%   step3e_roll_response.png

%% 1. Locate and load the Step 2d result

if nargin < 1 || isempty(projectRoot)
    % Default location of this file: <project root>/control/lateral.
    scriptFolder = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(fileparts(scriptFolder));
end

if nargin < 2 || isempty(resultsRoot)
    resultsRoot = fullfile(projectRoot, 'figures', 'step3e');
end

inFile = fullfile(projectRoot, 'figures', 'step2d', 'step2d_results.mat');

if ~isfile(inFile)
    error('F16:MissingStep2d', ...
          'Step 2d MAT-file not found:\n%s\nCheck the projectRoot argument.', ...
          inFile);
end

s = load(inFile, 'A_lat', 'B_lat', 'xu', ...
                 'alt_ft', 'vel_fps', 'fidelity');

assert(s.fidelity == 1 && s.alt_ft == 10000 && s.vel_fps == 600, ...
       'This experiment expects the HIFI trim at 10,000 ft and 600 ft/s.');

A = s.A_lat;
B = s.B_lat;

assert(isequal(size(A), [4 4]) && isequal(size(B), [4 2]), ...
       'Expected A_lat to be 4-by-4 and B_lat to be 4-by-2.');

%% 2. Design the roll-hold controller

% Aircraft states: [beta; phi; p; r], in radians and rad/s.
% Surface inputs:  [aileron; rudder], in degrees.
Cphi = [0 1 0 0];

servoRate  = 20.2;   % 1/s
commandDeg = 5;      % bank-angle command, deg
stepTime   = 1;      % command begins at t = 1 s
stopTime   = 30;     % s
dt         = 0.01;   % s

% Integral state: z_dot = phi_reference - phi.
Q = diag(1 ./ deg2rad([3 5 20 10 4]).^2);
R = diag(1 ./ [4 4].^2);

Ai = [A,     zeros(4,1);
      -Cphi, 0];

Bi = [B;
      zeros(1,2)];

K  = lqr(Ai, Bi, Q, R);
Kx = K(:,1:4);
Ki = K(:,5);

% Closed-loop state order:
% [beta; phi; p; r; aileron_servo; rudder_servo; integral_error].
Acl = [A,              B,                    zeros(4,1);
       -servoRate*Kx, -servoRate*eye(2),    -servoRate*Ki;
       -Cphi,          zeros(1,2),           0];

poles = eig(Acl);
assert(all(real(poles) < 0), ...
       'Closed loop including the surface servos is unstable.');

%% 3. Create the output folder and Simulink model

mdl = 'F16_step3e_linear_roll';

assert(~bdIsLoaded(mdl), ...
       'Save and close the open F16_step3e_linear_roll model before running.');

if ~isfolder(resultsRoot)
    [ok, msg] = mkdir(resultsRoot);
    assert(ok, 'Could not create the Step 3e results folder: %s', msg);
end

outDir = tempname(resultsRoot);
[ok, msg] = mkdir(outDir);
assert(ok, 'Could not create the run folder: %s', msg);

new_system(mdl);
modelCleanup = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

set_param(mdl, ...
    'StartTime', '0', ...
    'StopTime', num2str(stopTime), ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', num2str(dt,17), ...
    'ReturnWorkspaceOutputs', 'on');

add_block('simulink/Sources/Step', [mdl '/Bank reference rad'], ...
    'Time', num2str(stepTime,17), ...
    'Before', '0', ...
    'After', mat2str(deg2rad(commandDeg),17), ...
    'Position', [40 65 100 100]);

add_block('simulink/Signal Routing/Mux', [mdl '/Reference and states'], ...
    'Inputs', '2', ...
    'Position', [170 60 175 155]);

% Controller input:  [reference; beta; phi; p; r].
% Controller output: two surface-command increments in degrees.
addSS('Roll hold LQI', ...
      0, [1 -Cphi], -Ki, [zeros(2,1) -Kx], ...
      [230 70 355 125]);

addSS('Surface servos', ...
      -servoRate*eye(2), servoRate*eye(2), eye(2), zeros(2), ...
      [412 70 533 125]);

addSS('Lateral aircraft', ...
      A, B, eye(4), zeros(4,2), ...
      [597 70 718 125]);

wire('Bank reference rad/1', 'Reference and states/1');
wire('Lateral aircraft/1', 'Reference and states/2');
wire('Reference and states/1', 'Roll hold LQI/1');
wire('Roll hold LQI/1', 'Surface servos/1');
wire('Surface servos/1', 'Lateral aircraft/1');

logSignal('Roll hold LQI', 'commands', [360 215 472 245]);
logSignal('Surface servos', 'surfaces', [530 185 630 215]);
logSignal('Lateral aircraft', 'states', [777 75 872 107]);

save_system(mdl, fullfile(outDir, [mdl '.slx']));

%% 4. Run the Simulink simulation

o = sim(mdl);

t     = o.states.Time(:);
x     = o.states.Data;
u     = o.commands.Data;
delta = o.surfaces.Data;

phi = rad2deg(x(:,2));
ref = commandDeg * (t >= stepTime);

%% 5. Independent verification using the matrix exponential
%
% For elapsed time tau >= 0 after the step:
%
%   X_dot = Acl*X + Br*referenceRad,    X(0) = 0.
%
% Append a constant state equal to 1:
%
%   d/dt [X] = [Acl   Br*referenceRad] [X]
%        [1]   [0            0       ] [1]
%
% expm(F*tau) then gives the forced response at any logged time.
% The reference enters only the integral-error equation.

active = (t >= stepTime);
ta = t(active) - stepTime;
ph = phi(active);

Br = [zeros(6,1); 1];
referenceRad = deg2rad(commandDeg);

F = [Acl,        Br*referenceRad;
     zeros(1,7), 0];

initialAugmentedState = [zeros(7,1); 1];
analyticDeg = zeros(size(ta));

for k = 1:numel(ta)
    augmentedState = expm(F * ta(k)) * initialAugmentedState;

    % State 2 of the closed-loop system is bank angle in radians.
    analyticDeg(k) = rad2deg(augmentedState(2));
end

checkDeg = max(abs(ph - analyticDeg));

fprintf('\nMaximum bank difference, Simulink vs expm: %.9g deg\n', ...
        checkDeg);

assert(checkDeg < 0.01, ...
       'Bank trace differs from the matrix-exponential check by %.6g deg.', ...
       checkDeg);

%% 6. Calculate tracking metrics

% Rise and settling times are measured from the command at t = 1 s.
t10 = crossing(ta, ph, 0.1*commandDeg);
t90 = crossing(ta, ph, 0.9*commandDeg);
rise = t90 - t10;

overshoot = 100 * max(0, max(ph) - commandDeg) / commandDeg;

% For a 5 deg command, the 2 percent band is 4.9 to 5.1 deg.
outside = find(abs(ph - commandDeg) > 0.02*commandDeg, 1, 'last');

if isempty(outside)
    settling = 0;
elseif outside == numel(ta)
    settling = NaN;
else
    settling = ta(outside + 1);
end

finalError = commandDeg - mean(phi(t >= stopTime - 1));

metrics = table(rise, overshoot, settling, finalError, checkDeg, ...
    'VariableNames', {'Rise_s', 'Overshoot_pct', 'Settling2pct_s', ...
                      'Final1sError_deg', 'MatrixCheck_deg'});

% Convert increments to total surface angles before taking peak magnitudes.
surfaceTrim = reshape(s.xu(15:16), 1, 2);
peakCommand = max(abs(u + surfaceTrim), [], 1);
peakApplied = max(abs(delta + surfaceTrim), [], 1);

disp(metrics);
fprintf('Peak absolute applied aileron: %.4f deg\n', peakApplied(1));
fprintf('Peak absolute applied rudder:  %.4f deg\n', peakApplied(2));

%% 7. Save the Step 3f input and the report figure

writetable(metrics, fullfile(outDir, 'tracking_metrics.csv'));

save(fullfile(outDir, 'step3e_roll_hold.mat'), ...
    's', 'Kx', 'Ki', 'Q', 'R', 'Cphi', 'poles', ...
    'servoRate', 'commandDeg', 'stepTime', 'stopTime', 'dt', ...
    't', 'x', 'phi', 'ref', 'u', 'delta', 'metrics', ...
    'peakApplied', 'peakCommand');

fig = figure('Visible', 'off', 'Renderer', 'painters', ...
             'Color', 'w', 'Position', [80 60 900 650]);
figCleanup = onCleanup(@() close(fig)); %#ok<NASGU>

subplot(2,1,1);
stairs(t, ref, 'k--', 'LineWidth', 1.4);
hold on;
plot(t, phi, 'b', 'LineWidth', 1.5);
grid on;
ylabel('Bank angle (deg)');
legend('Command', 'Linear response', 'Location', 'southeast');
title('Step 3e: linear bank hold at 10,000 ft and 600 ft/s');

subplot(2,1,2);
plot(t, delta, 'LineWidth', 1.3);
grid on;
xlabel('Time (s)');
ylabel('Deflection from trim (deg)');
legend('Aileron', 'Rudder', 'Location', 'best');

print(fig, fullfile(outDir, 'step3e_roll_response.png'), '-dpng', '-r180');

fprintf('\nStep 3e files saved in:\n%s\n', outDir);

%% Nested functions for building this model

    function addSS(name, a, b, c, d, pos)
        add_block('simulink/Continuous/State-Space', [mdl '/' name], ...
            'A', mat2str(a,17), ...
            'B', mat2str(b,17), ...
            'C', mat2str(c,17), ...
            'D', mat2str(d,17), ...
            'X0', '0', ...
            'Position', pos);
    end

    function wire(from, to)
        add_line(mdl, from, to, 'autorouting', 'on');
    end

    function logSignal(from, name, pos)
        add_block('simulink/Sinks/To Workspace', [mdl '/' name], ...
            'VariableName', name, ...
            'SaveFormat', 'Timeseries', ...
            'Decimation', '1', ...
            'MaxDataPoints', 'inf', ...
            'Position', pos);

        wire([from '/1'], [name '/1']);
    end
end

function tc = crossing(t, y, level)
% First upward threshold crossing, linearly interpolated between samples.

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