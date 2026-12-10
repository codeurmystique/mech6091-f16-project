%% F16_step3f_nonlinear_closed_loop.m   (version 2: full autopilot, longitudinal + lateral)
% MECH 6091 F-16 project - Step 3f:
% "Linear controller in feedback with nonlinear airplane dynamics."
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): take the SAME Autopilot block from 3e (both autopilots,
% not a single gain changed) and let it fly the professor's NONLINEAR F-16: the full
% nlplant model with all the aerodynamic tables, the leading-edge flap, and
% the course actuators (rate limits, saturations, engine lag). Then compare
% with the linear result from 3e. Where they agree, the linear design holds;
% where they differ, we learn what the linear model leaves out (for 3g/3h).
%
%   h_cmd, V_cmd, psi_cmd -> [Autopilot (3e)] -> [Trim + actuators] -> [F-16 nonlinear (course)] -+
%                                 ^                                                               |
%                                 |__ [Sensors: deviations from trim, V alpha theta q h beta phi p r psi]
%
% The script does 6 things:
%   1. trims the nonlinear F-16 at 10,000 ft, 600 ft/s, HIFI (same as Steps 0
%      and 2d; no questions asked, unlike runF16Sim)
%   2. builds sim\F16_step3f_nonlinear_CL.slx from four superblocks:
%        "Autopilot"                    copied unchanged from the 3e model
%        "Trim + actuators"             trim values + the course actuator blocks
%        "F-16 nonlinear model (course)" the course plant (nlplant), state
%                                       integrator and leading-edge flap,
%                                       copied from F16Block
%        "Sensors"                      full state -> deviations from trim
%   3. run 1 (the outline's test, constant speed): climb 330 ft AND turn
%      10 deg, both commanded at t = 5 s
%      run 2: 33 ft/s speed step at t = 5 s, altitude and heading held
%   4. compares each run with the linear design models (as in 3e)
%   5. reports how much the longitudinal and lateral motions disturb each
%      other (they are separate in the linear model, coupled in the real one)
%   6. saves figures and step3f_results.mat (full 12-state history, used
%      later for the 3D animation)
%
% Why the step comes at t = 5 s: the first seconds show the jet holding trim
% (the course leading-edge flap actuator starts from 0 and settles first).
% Solver: fixed-step ode5 as in F16Block, step 0.005 s (F16Block uses 0.001;
% 0.005 is 4 times faster and still about 10 times smaller than the fastest
% time constant, the 0.05 s elevator servo).
%
% INPUT : figures\step3_altSpeed\step3_altSpeed_results.mat (gains and linear model)
%         figures\step3_lateral\step3_lateral_results.mat (lateral gains)
%         control\F16_step3e_linear_CL.slx (the Autopilot block, version 2)
%         sim\F16Block.slx (the course plant and flap blocks)
% OUTPUT: sim\F16_step3f_nonlinear_CL.slx, figures\step3f\*

clear; clc; close all; bdclose all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091';
pkgDir = fullfile(base, 'F16_Russell (2003)_Original');
simDir = fullfile(base, 'sim');
figDir = fullfile(base, 'figures', 'step3f');
mdl    = 'F16_step3f_nonlinear_CL';
alt_ft = 10000;  vel_fps = 600;  fidelity = 1;      % HIFI
tStep  = 5;  Tend = 60;  dt = 0.005;
if ~exist(figDir, 'dir'), mkdir(figDir); end
addpath(genpath(pkgDir));                 % course files (nlplant, actuator library, pictures)
r2d = 180/pi;

% open the two source models by full path BEFORE changing folder
load_system(fullfile(simDir, 'F16Block.slx'));
load_system(fullfile(base, 'control', 'F16_step3e_linear_CL.slx'));
load_system('F16_Actuator_Library');
cd(pkgDir);                               % nlplant reads its .dat tables from here

%% 1. Trim (same method and settings as Step 2d)
global altitude velocity fi_flag_Simulink
global phi psi p q r phi_weight theta_weight psi_weight
altitude = alt_ft;  velocity = vel_fps;  fi_flag_Simulink = fidelity;
phi = 0; psi = 0; p = 0; q = 0; r = 0;
phi_weight = 10; theta_weight = 10; psi_weight = 10;
UX   = [5000; -0.09; 8.49*pi/180; 0.01; -0.01];
opts = optimset('TolFun',1e-10,'TolX',1e-10,'MaxFunEvals',5e4,'MaxIter',1e4,'Display','off');
prevCost = Inf;
for k = 1:10
    [UX, cost] = fminsearch(@trimfun, UX, opts);
    if prevCost - cost <= 1e-12*max(1, prevCost), break; end
    prevCost = cost;
end
[cost, ~, xu] = trimfun(UX);
trim_state   = xu(1:12);
trim_thrust  = xu(13);
trim_control = [xu(14); xu(15); xu(16)];      % elevator, aileron, rudder (deg)
fprintf('Trim (HIFI, %.0f ft, %.0f ft/s): alpha %.3f deg, thrust %.3f lb, elevator %.3f deg, LEF %.3f deg, cost %.2e\n', ...
        alt_ft, vel_fps, xu(8)*r2d, trim_thrust, trim_control(1), xu(17), cost);

% Gains (unchanged from design parts 1-7) and the linear closed loops for comparison
S = load(fullfile(base,'figures','step3_altSpeed','step3_altSpeed_results.mat'));
S3 = load(fullfile(base,'figures','step3_lateral','step3_lateral_results.mat'));
S1 = load(fullfile(base,'figures','step2d','step2d_results.mat'), 'A_lat','B_lat');
% Sensors: pick [V alpha theta q h beta phi p r psi] from the 12 course states
% (course order: npos epos alt phi theta psi Vt alpha beta p q r), convert to ft/s, deg, deg/s, ft
Cmeas = zeros(10,12);
Cmeas(1,7) = 1;  Cmeas(2,8) = r2d;  Cmeas(3,5) = r2d;  Cmeas(4,11) = r2d;  Cmeas(5,3) = 1;
Cmeas(6,9) = r2d;  Cmeas(7,4) = r2d;  Cmeas(8,10) = r2d;  Cmeas(9,12) = r2d;  Cmeas(10,6) = r2d;
y0 = Cmeas*trim_state;                     % trim values, subtracted to get deviations
vars = struct('Ka',S.Ka,'Kq',S.Kq,'KP',S.KP,'KI',S.KI,'KV',S.KV,'KIV',S.KIV,'Kh',S.Kh, ...
              'Kr',S3.Kr,'Kp_roll',S3.Kp,'Kphi',S3.Kphi,'Kpsi',S3.Kpsi,'tau_w',S3.tau_w,'psi_step',0, ...
              'trim_state',trim_state,'trim_thrust',trim_thrust,'trim_control',trim_control, ...
              'fi_flag_Simulink',fidelity,'Cmeas',Cmeas,'y0',y0,'tStep',tStep, ...
              'h_step',0,'V_step',0,'delta_T',dt);
fn = fieldnames(vars);
for i = 1:numel(fn), assignin('base', fn{i}, vars.(fn{i})); end

%% 2. Build the model
mdlFile = fullfile(simDir, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(mdlFile, 'file'), delete(mdlFile); end
new_system(mdl);
set_param(mdl, 'StopTime', num2str(Tend), 'SolverType', 'Fixed-step', ...
          'Solver', 'ode5', 'FixedStep', 'delta_T');
lib = struct('step','simulink/Sources/Step', 'sum','simulink/Math Operations/Sum', ...
             'gain','simulink/Math Operations/Gain', 'const','simulink/Sources/Constant', ...
             'int','simulink/Continuous/Integrator', 'mux','simulink/Signal Routing/Mux', ...
             'demux','simulink/Signal Routing/Demux', 'tows','simulink/Sinks/To Workspace', ...
             'in','simulink/Sources/In1', 'out','simulink/Sinks/Out1', ...
             'sub','simulink/Ports & Subsystems/Subsystem');
pos = @(c, r) [60+150*c, 40+80*r, 60+150*c+70, 40+80*r+40];
tall = [0 0 -60 60];

% ---------- superblock: Trim + actuators ----------
TA = [mdl '/Trim + actuators'];
add_block(lib.sub, TA, 'Position', [560 140 700 260]);  emptySub(TA);
a = @(lb, n, ps, varargin) add_block(lb, [TA '/' n], 'Position', ps, varargin{:});
a(lib.in,    'Autopilot [dT; de; da; dr]', pos(0,1)+[0 0 -40 -20]);
a(lib.const, 'Trim [T; ele; ail; rud]', pos(0,2), 'Value', '[trim_thrust; trim_control]');
a(lib.sum,   'Add trim', pos(1,1)+[0 0 -40 0], 'Inputs', '++');
a(lib.demux, 'Split', pos(2,1)+[0 0 -60 140], 'Outputs', '4');
add_block(sprintf('F16_Actuator_Library/Thrust\nModel'),     [TA '/Thrust model'],      'Position', pos(3,0));
add_block(sprintf('F16_Actuator_Library/Elevator\nActuator'), [TA '/Elevator actuator'], 'Position', pos(3,1));
add_block(sprintf('F16_Actuator_Library/Aileron\nActuator'),  [TA '/Aileron actuator'],  'Position', pos(3,2));
add_block(sprintf('F16_Actuator_Library/Rudder\nActuator'),   [TA '/Rudder actuator'],   'Position', pos(3,3));
a(lib.mux,   'Controls', pos(4,1)+[0 0 -60 140], 'Inputs', '4');
a(lib.out,   'Controls [T ele ail rud]', pos(5,2)+[0 0 -40 -20]);
l = @(x, y) add_line(TA, x, y, 'autorouting', 'smart');
l('Autopilot [dT; de; da; dr]/1','Add trim/1');   l('Trim [T; ele; ail; rud]/1','Add trim/2');
l('Add trim/1','Split/1');
l('Split/1','Thrust model/1');            l('Split/2','Elevator actuator/1');
l('Split/3','Aileron actuator/1');        l('Split/4','Rudder actuator/1');
l('Thrust model/1','Controls/1');         l('Elevator actuator/1','Controls/2');
l('Aileron actuator/1','Controls/3');     l('Rudder actuator/1','Controls/4');
l('Controls/1','Controls [T ele ail rud]/1');

% ---------- superblock: F-16 nonlinear model (course) ----------
NL = [mdl '/F-16 nonlinear model (course)'];
add_block(lib.sub, NL, 'Position', [800 140 960 260]);  emptySub(NL);
b = @(lb, n, ps, varargin) add_block(lb, [NL '/' n], 'Position', ps, varargin{:});
b(lib.in, 'Controls [T ele ail rud]', pos(0,1)+[0 0 -40 -20]);
add_block(sprintf('F16Block/F-16 Non-linear\nPlant'), [NL '/F-16 Non-linear Plant'], 'Position', pos(1,0)+[0 0 30 120]);
b(lib.demux, 'Split xdot', pos(2,1)+tall, 'Outputs', '[12 6]');
b(lib.int,   'Integrate states', pos(3,0)+[0 0 -20 0], 'InitialCondition', 'trim_state');
add_block('F16Block/Leading Edge Flap', [NL '/Leading Edge Flap'], 'Position', pos(2,3)+[0 0 30 0]);
b(lib.out, 'State x (12)', pos(5,0)+[0 0 -40 -20]);
b(lib.out, 'nx ny nz Mach qbar ps', pos(5,2)+[0 0 -40 -20]);
l = @(x, y) add_line(NL, x, y, 'autorouting', 'smart');
l('Integrate states/1','F-16 Non-linear Plant/1');
l('Controls [T ele ail rud]/1','F-16 Non-linear Plant/2');
l('Leading Edge Flap/1','F-16 Non-linear Plant/3');
l('F-16 Non-linear Plant/1','Split xdot/1');
l('Split xdot/1','Integrate states/1');
l('Integrate states/1','Leading Edge Flap/1');
l('Integrate states/1','State x (12)/1');
l('Split xdot/2','nx ny nz Mach qbar ps/1');

% ---------- superblock: Sensors ----------
SE = [mdl '/Sensors'];
add_block(lib.sub, SE, 'Position', [560 340 700 420]);  emptySub(SE);
c = @(lb, n, ps, varargin) add_block(lb, [SE '/' n], 'Position', ps, varargin{:});
c(lib.in,    'State x (12)', pos(0,0)+[0 0 -40 -20]);
c(lib.gain,  'Pick 10 states (deg)', pos(1,0), 'Gain', 'Cmeas', 'Multiplication', 'Matrix(K*u)');
c(lib.const, 'Trim values', pos(1,1), 'Value', 'y0');
c(lib.sum,   'Deviation', pos(2,0)+[0 0 -40 0], 'Inputs', '+-');
c(lib.out,   'Measured [dV dalpha dtheta q dh beta phi p r dpsi]', pos(3,0)+[0 0 -40 -20]);
l = @(x, y) add_line(SE, x, y, 'autorouting', 'smart');
l('State x (12)/1','Pick 10 states (deg)/1');
l('Pick 10 states (deg)/1','Deviation/1');  l('Trim values/1','Deviation/2');
l('Deviation/1','Measured [dV dalpha dtheta q dh beta phi p r dpsi]/1');

% ---------- Autopilot: the 3e block, copied unchanged ----------
add_block('F16_step3e_linear_CL/Autopilot', [mdl '/Autopilot'], 'Position', [300 100 460 340]);

% ---------- top level ----------
add_block(lib.step, [mdl '/h_cmd'], 'Time','tStep', 'Before','0', 'After','h_step', 'Position',[120 135 160 165]);
add_block(lib.step, [mdl '/V_cmd'], 'Time','tStep', 'Before','0', 'After','V_step', 'Position',[120 215 160 245]);
add_block(lib.step, [mdl '/psi_cmd'], 'Time','tStep', 'Before','0', 'After','psi_step', 'Position',[120 295 160 325]);
add_block(lib.mux,  [mdl '/Log'], 'Inputs','4', 'Position',[1080 120 1085 300]);
add_block(lib.tows, [mdl '/nl_out'], 'VariableName','nl_out', 'SaveFormat','Array', 'Position',[1140 195 1220 225]);
L = @(x, y) add_line(mdl, x, y, 'autorouting', 'smart');
L('h_cmd/1','Autopilot/1');  L('V_cmd/1','Autopilot/2');  L('psi_cmd/1','Autopilot/3');  L('Sensors/1','Autopilot/4');
L('Autopilot/1','Trim + actuators/1');
L('Trim + actuators/1','F-16 nonlinear model (course)/1');
L('F-16 nonlinear model (course)/1','Sensors/1');
L('F-16 nonlinear model (course)/1','Log/1');      % 12 states
L('Trim + actuators/1','Log/2');                    % 4 actual surface/thrust values
L('F-16 nonlinear model (course)/2','Log/3');      % nx ny nz Mach qbar ps
L('Autopilot/1','Log/4');                           % autopilot command [dT; de; da; dr]
L('Log/1','nl_out/1');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl, mdlFile);
fprintf('Model built: %s\n', mdlFile);
% The blocks are now copied, so the source models can be closed. This avoids
% the "F16Block is shadowed" warning (sim\F16Block.slx and the course's
% F16Block.mdl have the same name; harmless here, but noisy).
close_system('F16Block', 0);  close_system('F16_step3e_linear_CL', 0);
try
    print(['-s' mdl], '-dpng', fullfile(figDir, 'step3f_diagram.png'));
catch
end

%% 3-5. Two runs, compared with the linear design models
CLlon = S.CL;                                         % h, V, theta, alpha, de, thrust
[Al,Bl,Cl,Dl] = buildLat(S1.A_lat, S1.B_lat, S3.Kr, S3.Kp, S3.Kphi, S3.Kpsi, 1/20.2, S3.tau_w);
CLlat = ss(Al,Bl,Cl,Dl);                              % beta, phi, p, r, psi, da, dr
runs = {'Climbing turn: +330 ft and +10 deg heading, constant speed', 330, 0, 10;
        'Speed step: +33 ft/s, altitude and heading held', 0, 33, 0};
t = (0:0.01:Tend)';  after = t >= tStep;  ta = t(after) - tStep;
fprintf('\n===== STEP 3f: linear autopilot + NONLINEAR F-16 (course model) =====\n');
res = struct();
for k = 1:2
    [name, hs, vs, ps] = runs{k,:};
    assignin('base','h_step',hs);  assignin('base','V_step',vs);  assignin('base','psi_step',ps);
    tic; out = sim(mdl); tRun = toc;
    Y = interp1(out.tout, out.get('nl_out'), t);      % [x(12) u(4) extras(6) cmd(4)]
    x = Y(:,1:12);  u = Y(:,13:16);  ex = Y(:,17:22);
    % changes from trim, same 12 signals as the 3e plots
    nl12 = [x(:,3)-trim_state(3), x(:,7)-trim_state(7), (x(:,5)-trim_state(5))*r2d, ...
            (x(:,8)-trim_state(8))*r2d, u(:,2)-trim_control(1), u(:,1)-trim_thrust, ...
            (x(:,6)-trim_state(6))*r2d, x(:,4)*r2d, x(:,9)*r2d, x(:,12)*r2d, ...
            u(:,3)-trim_control(2), u(:,4)-trim_control(3)];
    uc = zeros(numel(t),1);  uc(after) = 1;           % commands switch on at tStep
    ylon = lsim(CLlon, [hs*uc vs*uc], t);
    ylat = lsim(CLlat, ps*uc, t);
    ref12 = [ylon(:,1:6), ylat(:,5), ylat(:,2), ylat(:,1), ylat(:,4), ylat(:,6), ylat(:,7)];
    d = max(abs(nl12 - ref12), [], 1);
    fprintf('\nRun %d: %s   (simulated %d s in %.1f s)\n', k, name, Tend, tRun);
    if hs ~= 0
        ih = stepinfo(nl12(after,1), ta, hs, 'SettlingTimeThreshold', 0.05);
        fprintf('  altitude: overshoot %.3f %%, settling (5%%) %.3f s after the step, value at %d s %.3f ft (target %.3f)\n', ...
                ih.Overshoot, ih.SettlingTime, Tend, nl12(end,1), hs);
    end
    if ps ~= 0
        ip = stepinfo(nl12(after,7), ta, ps, 'SettlingTimeThreshold', 0.05);
        fprintf('  heading : overshoot %.3f %%, settling (5%%) %.3f s after the step, value at %d s %.3f deg (target %.3f)\n', ...
                ip.Overshoot, ip.SettlingTime, Tend, nl12(end,7), ps);
        fprintf('            bank max %.3f deg, sideslip max %.3f deg\n', max(abs(nl12(:,8))), max(abs(nl12(:,9))));
    else
        fprintf('  heading held within %.3f deg, bank within %.3f deg\n', max(abs(nl12(:,7))), max(abs(nl12(:,8))));
    end
    if vs ~= 0
        iv = stepinfo(nl12(after,2), ta, vs, 'SettlingTimeThreshold', 0.05);
        fprintf('  speed   : overshoot %.3f %%, settling (5%%) %.3f s after the step, value at %d s %.3f ft/s (target %.3f)\n', ...
                iv.Overshoot, iv.SettlingTime, Tend, nl12(end,2), vs);
        fprintf('  altitude held within %.3f ft\n', max(abs(nl12(:,1))));
    else
        fprintf('  speed held within %.3f ft/s\n', max(abs(nl12(:,2))));
    end
    fprintf('  largest difference nonlinear vs linear: h %.3f ft, V %.3f ft/s, heading %.3f deg, bank %.3f deg\n', d([1 2 7 8]));
    fprintf('  surfaces used: elevator %.3f to %.3f deg (+-25), aileron %.3f to %.3f deg (+-21.5), rudder %.3f to %.3f deg (+-30)\n', ...
            min(u(:,2)), max(u(:,2)), min(u(:,3)), max(u(:,3)), min(u(:,4)), max(u(:,4)));
    fprintf('  thrust %.3f to %.3f lb (1000 to 19000); load factor nz %.3f to %.3f g\n', ...
            min(u(:,1)), max(u(:,1)), min(ex(:,3)), max(ex(:,3)));
    res(k).name = name; res(k).t = t; res(k).x = x; res(k).u = u; res(k).extras = ex;
    res(k).nl12 = nl12; res(k).ref12 = ref12; res(k).maxdiff = d;
    plotRun(sprintf('Step3f run %d', k), t, nl12, ref12, {'Nonlinear F-16 (3f)','Linear model (3e)'}, ...
            sprintf('Step 3f, run %d: %s', k, name), figDir, sprintf('step3f_run%d', k));
end
save(fullfile(figDir, 'step3f_results.mat'), 'res', 'trim_state', 'trim_thrust', 'trim_control', ...
     'xu', 'tStep', 'Tend', 'dt');
fprintf('\nSaved figures and step3f_results.mat in %s\n', figDir);
cd(base);
open_system(mdl);

%% ===== Local function =====
function emptySub(sub)
% A new Subsystem block comes with In1 -> Out1 wired inside; remove them.
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']);  delete_block([sub '/Out1']);
end
function [Am,Bm,Cm,Dm] = buildLat(A,B,Kr,Kp,Kphi,Kpsi,tau,tau_w)
% Lateral design model (same as F16_step3_lateral.m, heading-hold mode).
    r2d = 180/pi;  n = 8;  Am = zeros(n);  Bm = zeros(n,1);
    Am(1:4,1:4) = A;  Am(1:4,5) = B(:,1);  Am(1:4,6) = B(:,2);
    Am(5,5) = -1/tau;  Am(6,6) = -1/tau;
    Am(7,4) = r2d/tau_w;  Am(7,7) = -1/tau_w;  Am(8,4) = 1;
    rwo = zeros(1,n);  rwo(4) = r2d;  rwo(7) = -1;
    phic = zeros(1,n); phic(8) = -Kpsi*r2d;  phicB = Kpsi;
    eph = phic;  eph(2) = eph(2) - r2d;
    da = -Kphi*eph;  da(3) = da(3) + Kp*r2d;  daB = -Kphi*phicB;
    dr = Kr*rwo;
    Am(5,:) = Am(5,:) + da/tau;  Bm(5) = daB/tau;  Am(6,:) = Am(6,:) + dr/tau;
    Cm = [r2d*eye(4) zeros(4,4); zeros(1,7) r2d; da; dr];  Dm = [zeros(5,1); daB; 0];
end
function plotRun(figName, t, y1, y2, leg, ttl, figDir, fname)
    lbl = {'\Deltah (ft)','\DeltaV (ft/s)','\Delta\theta (deg)','\Delta\alpha (deg)', ...
           '\Delta\delta_e (deg)','\DeltaT (lb)','\Delta\psi heading (deg)','\phi bank (deg)', ...
           '\beta sideslip (deg)','r (deg/s)','\Delta\delta_a (deg)','\Delta\delta_r (deg)'};
    f = figure('Name', figName, 'Units','normalized', 'OuterPosition',[0.05 0.03 0.75 0.94]);
    tiledlayout(4, 3, 'TileSpacing', 'compact');
    for i = 1:12
        nexttile; plot(t, y1(:,i), t, y2(:,i), '--', 'LineWidth', 1.2); grid on; ylabel(lbl{i});
        if i >= 10, xlabel('Time (s)'); end
        if i == 1, legend(leg, 'Location', 'best'); end
    end
    sgtitle(ttl);
    exportgraphics(f, fullfile(figDir, [fname '.png']), 'Resolution', 300);
    savefig(f, fullfile(figDir, [fname '.fig']));
end