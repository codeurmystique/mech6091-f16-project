%% F16_step2d_linear_blocks.m
% MECH 6091 F-16 project - Step 2d (outline item d, second half):
% "Build a Simulink block for the linearized set of dynamics."
% Put together with Claude, Nov 29, 2026.
%
% WHAT IT DOES
%   Builds two Simulink models from the Step 2d results, without any
%   clicking (the script places and wires every block):
%     F16_linear_lon.slx : thrust + elevator -> linear longitudinal F-16
%     F16_linear_lat.slx : aileron + rudder  -> linear lateral F-16
%   Each has: input steps -> actuator (servo) blocks -> State-Space block
%   (A, B from Step 2d) -> outputs in ft/s, deg, deg/s -> To Workspace + Scope.
%   Then it runs each model for a 1 deg surface step and checks that Simulink
%   gives the same answer as MATLAB's lsim (it must: same equations).
%   These linear blocks are what Step 3e uses: our controllers will be wired
%   around them.
%
% INPUT : figures\step2d\step2d_results.mat (A_lon, B_lon, A_lat, B_lat)
% OUTPUT: linear\F16_linear_lon.slx, linear\F16_linear_lat.slx,
%         figures\step2d_blocks\*.png
%
% Units (as in Step 2d): states in ft/s and rad; surfaces in deg; thrust in lb.
% The State-Space block's C matrix converts the outputs to deg for reading.
% Servo: 20.2/(s+20.2), the course model's actuator (F16_Actuator_Library).
% Thrust has no actuator in the course model, so it goes straight in.

clear; clc; close all; bdclose all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091';
inFile = fullfile(base, 'figures', 'step2d', 'step2d_results.mat');
mdlDir = fullfile(base, 'linear');
figDir = fullfile(base, 'figures', 'step2d_blocks');
if ~exist(mdlDir, 'dir'), mkdir(mdlDir); end
if ~exist(figDir, 'dir'), mkdir(figDir); end

S = load(inFile, 'A_lon', 'B_lon', 'A_lat', 'B_lat');
A_lon = S.A_lon;  B_lon = S.B_lon;  A_lat = S.A_lat;  B_lat = S.B_lat;
r2d = 180/pi;
C_lon = diag([1 r2d r2d r2d]);      % outputs: V (ft/s), alpha, theta (deg), q (deg/s)
C_lat = diag([r2d r2d r2d r2d]);    % outputs: beta, phi (deg), p, r (deg/s)
Tend  = 10;                          % s
assignin('base', 'A_lon', A_lon); assignin('base', 'B_lon', B_lon);
assignin('base', 'A_lat', A_lat); assignin('base', 'B_lat', B_lat);
assignin('base', 'C_lon', C_lon); assignin('base', 'C_lat', C_lat);

%% 1. Longitudinal block: inputs [thrust (lb); elevator (deg)]
buildLinear('F16_linear_lon', mdlDir, 'A_lon', 'B_lon', 'C_lon', ...
    {'Thrust (lb)', 'Elevator (deg)'}, [false true], [0 1]);
%% 2. Lateral block: inputs [aileron (deg); rudder (deg)]
buildLinear('F16_linear_lat', mdlDir, 'A_lat', 'B_lat', 'C_lat', ...
    {'Aileron (deg)', 'Rudder (deg)'}, [true true], [1 0]);

%% 3. Run and check against lsim
cases = { 'F16_linear_lon', A_lon, B_lon, C_lon, [0 1], ...
              {'\DeltaV (ft/s)','\Delta\alpha (deg)','\Delta\theta (deg)','\Deltaq (deg/s)'}, ...
              '+1 deg elevator step (longitudinal linear block)';
          'F16_linear_lat', A_lat, B_lat, C_lat, [1 0], ...
              {'\Delta\beta (deg)','\Delta\phi (deg)','\Deltap (deg/s)','\Deltar (deg/s)'}, ...
              '+1 deg aileron step (lateral linear block)' };
fprintf('===== Simulink linear blocks vs lsim =====\n');
for k = 1:2
    [name, A, B, C, u0, labels, ttl] = cases{k,:};
    out = sim(name, 'StopTime', num2str(Tend), 'RelTol', '1e-8', 'AbsTol', '1e-10');
    tS = out.tout;  yS = out.get('y_out');
    % Simulink's variable-step solver gives unevenly spaced times; lsim needs
    % even spacing, so both are compared on the same even grid (0.01 s).
    t = (0:0.01:Tend)';
    y = interp1(tS, yS, t);
    % same system in MATLAB: servo on the surfaces, step applied at t = 0
    servo = tf(20.2, [1 20.2]);
    if k == 1, act = blkdiag(tf(1), servo); else, act = blkdiag(servo, servo); end
    sys = ss(A, B, C, zeros(4,2)) * act;
    yl = lsim(sys, repmat(u0, numel(t), 1), t);
    fprintf('%-15s largest difference Simulink vs lsim = %.2e\n', name, max(abs(y(:) - yl(:))));
    f = figure('Name', name);
    for i = 1:4
        subplot(2,2,i); plot(t, y(:,i), t, yl(:,i), '--', 'LineWidth', 1.2); grid on;
        ylabel(labels{i}); if i > 2, xlabel('Time (s)'); end
        if i == 1, legend('Simulink block', 'lsim', 'Location', 'best'); end
    end
    sgtitle(ttl);
    exportgraphics(f, fullfile(figDir, [name '_check.png']), 'Resolution', 300);
end
fprintf('\nModels saved in %s\nFigures saved in %s\n', mdlDir, figDir);
open_system('F16_linear_lon'); open_system('F16_linear_lat');   % show the diagrams

%% ===== Local function: build one linear model =====
function buildLinear(name, mdlDir, Aname, Bname, Cname, inNames, hasServo, stepOn)
    if bdIsLoaded(name), close_system(name, 0); end
    f = fullfile(mdlDir, [name '.slx']);
    if exist(f, 'file'), delete(f); end
    new_system(name);                 % built in memory; opened at the end
    set_param(name, 'StopTime', '10', 'SolverType', 'Variable-step', 'MaxStep', '0.01');
    mux = [name '/Inputs'];
    add_block('simulink/Signal Routing/Mux', mux, 'Inputs', '2', 'Position', [330 80 335 160]);
    for i = 1:2
        y0 = 60 + (i-1)*80;
        src = sprintf('%s/%s step', name, strtok(inNames{i}, ' '));
        add_block('simulink/Sources/Step', src, 'Time', '0', 'Before', '0', ...
                  'After', num2str(stepOn(i)), 'Position', [40 y0 80 y0+30]);
        if hasServo(i)
            sv = sprintf('%s/%s servo', name, strtok(inNames{i}, ' '));
            add_block('simulink/Continuous/Transfer Fcn', sv, 'Numerator', '20.2', ...
                      'Denominator', '[1 20.2]', 'Position', [150 y0-5 240 y0+35]);
            add_line(name, [get_param(src,'Name') '/1'], [get_param(sv,'Name') '/1']);
            add_line(name, [get_param(sv,'Name') '/1'], sprintf('Inputs/%d', i));
        else
            add_line(name, [get_param(src,'Name') '/1'], sprintf('Inputs/%d', i));
        end
    end
    plant = [name '/F-16 linear model'];
    add_block('simulink/Continuous/State-Space', plant, 'A', Aname, 'B', Bname, ...
              'C', Cname, 'D', 'zeros(4,2)', 'Position', [400 90 520 150]);
    add_line(name, 'Inputs/1', 'F-16 linear model/1');
    add_block('simulink/Sinks/To Workspace', [name '/y_out'], 'VariableName', 'y_out', ...
              'SaveFormat', 'Array', 'Position', [600 70 680 100]);
    add_block('simulink/Sinks/Scope', [name '/Scope'], 'Position', [600 140 640 180]);
    add_line(name, 'F-16 linear model/1', 'y_out/1');
    add_line(name, 'F-16 linear model/1', 'Scope/1');
    save_system(name, f);
end
