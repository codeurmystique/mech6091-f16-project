%% F16_step3e_linear_closed_loop.m   (version 2: full autopilot, longitudinal + lateral)
% MECH 6091 F-16 project - Step 3e:
% "Linear controller in feedback with linear airplane dynamics."
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): put our WHOLE autopilot (design parts 1-7) into Simulink
% as ONE autopilot block, connect it to ONE linear F-16 block (the Step 2d
% linear models, longitudinal + lateral), and fly the outline's test: a step
% command at constant velocity. Then check that Simulink gives the same
% answer as the design scripts (it must: same equations, now as blocks).
%
%   h_cmd, V_cmd, psi_cmd --> [ Autopilot ] --T, de, da, dr--> [ F-16 linear model ] --+
%                                  ^                                                    |
%                                  |_____ full state [V alpha theta q h beta phi p r psi]
%
% The script does 5 things:
%   1. loads all gains: longitudinal (K_alpha, K_q, K_P, K_I, K_V, K_IV, K_h)
%      and lateral (K_r, K_p_roll, K_phi, K_psi), and the Step 2d matrices
%   2. builds F16_step3e_linear_CL.slx with two superblocks:
%        "Autopilot"              both autopilots as gains, sums, integrators
%        "F-16 linear model (2d)" servos + one State-Space block with 10 states
%   3. run 1 (the outline's test, constant speed): climb 330 ft AND turn 10 deg
%      run 2: 33 ft/s speed step, altitude and heading held
%   4. compares each run with lsim of the design models (should match to
%      about one part in a million)
%   5. saves figures, pictures of the diagram, and step3e_results.mat
%
% Inside the Autopilot block (same equations as the design scripts):
%   LONGITUDINAL  theta_cmd = K_h*(h_cmd - h)                               altitude hold
%                 de = -[K_P*(theta_cmd - theta) + K_I*integral] + K_alpha*alpha + K_q*q
%                 thrust = K_V*(V_cmd - V) + K_IV*integral(V_cmd - V)       speed hold
%   LATERAL       phi_cmd = K_psi*(psi_cmd - psi)                           heading hold
%                 da = -K_phi*(phi_cmd - phi) + K_p_roll*p                  roll hold
%                 dr = K_r * washout(r), washout = tau_w*s/(tau_w*s + 1)     yaw damper
% Units: h ft, V ft/s, angles deg, rates deg/s, thrust lb (changes from trim).
%
% INPUT : figures\step2d\step2d_results.mat, figures\step3_altSpeed\step3_altSpeed_results.mat,
%         figures\step3_lateral\step3_lateral_results.mat
% OUTPUT: control\F16_step3e_linear_CL.slx, figures\step3e\*

clear; clc; close all; bdclose all;

%% 1. Settings and gains
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091';
mdlDir = fullfile(base, 'control');
figDir = fullfile(base, 'figures', 'step3e');
if ~exist(figDir, 'dir'), mkdir(figDir); end
mdl  = 'F16_step3e_linear_CL';
Tend = 60;  tau = 1/20.2;  r2d = 180/pi;

S1 = load(fullfile(base,'figures','step2d','step2d_results.mat'), 'A_lon','B_lon','A_lat','B_lat');
S2 = load(fullfile(base,'figures','step3_altSpeed','step3_altSpeed_results.mat'));
S3 = load(fullfile(base,'figures','step3_lateral','step3_lateral_results.mat'));
P = struct('Ka',S2.Ka, 'Kq',S2.Kq, 'KP',S2.KP, 'KI',S2.KI, 'KV',S2.KV, 'KIV',S2.KIV, ...
           'Kh',S2.Kh, 'V0',S2.V0, 'Kr',S3.Kr, 'Kp_roll',S3.Kp, 'Kphi',S3.Kphi, ...
           'Kpsi',S3.Kpsi, 'tau_w',S3.tau_w, 'h_step',330, 'V_step',0, 'psi_step',10);
fprintf('Longitudinal gains: K_alpha %.3f, K_q %.3f, K_P %.3f, K_I %.3f, K_V %.3f, K_IV %.3f, K_h %.3f\n', ...
        P.Ka, P.Kq, P.KP, P.KI, P.KV, P.KIV, P.Kh);
fprintf('Lateral gains:      K_r %.3f, K_p_roll %.3f, K_phi %.3f, K_psi %.3f (washout %.1f s)\n', ...
        P.Kr, P.Kp_roll, P.Kphi, P.Kpsi, P.tau_w);

% Linear F-16, 10 states [V alpha theta q h | beta phi p r psi], inputs [T de da dr]
A_full = blkdiag([S1.A_lon zeros(4,1); 0 -P.V0 P.V0 0 0], ...      % h_dot = V0*(theta - alpha)
                 [S1.A_lat zeros(4,1); 0 0 0 1 0]);                % psi_dot = r
B_full = blkdiag([S1.B_lon; 0 0], [S1.B_lat; 0 0]);
C_full = diag([1 r2d r2d r2d 1 r2d r2d r2d r2d r2d]);              % ft/s, deg, deg, deg/s, ft, deg...
P.A_full = A_full;  P.B_full = B_full;  P.C_full = C_full;
fn = fieldnames(P);
for i = 1:numel(fn), assignin('base', fn{i}, P.(fn{i})); end      % the blocks read these

%% 2. Build the model
if bdIsLoaded(mdl), close_system(mdl, 0); end
mdlFile = fullfile(mdlDir, [mdl '.slx']);
if exist(mdlFile, 'file'), delete(mdlFile); end
old = fullfile(mdlDir, 'longitudinal', [mdl '.slx']);              % version 1 location
if exist(old, 'file'), delete(old); end
new_system(mdl);
set_param(mdl, 'StopTime', num2str(Tend), 'SolverType', 'Variable-step', ...
          'Solver', 'ode45', 'MaxStep', '0.01', 'RelTol', '1e-8', 'AbsTol', '1e-10');
lib = struct('step','simulink/Sources/Step', 'sum','simulink/Math Operations/Sum', ...
             'gain','simulink/Math Operations/Gain', 'int','simulink/Continuous/Integrator', ...
             'mux','simulink/Signal Routing/Mux', 'demux','simulink/Signal Routing/Demux', ...
             'tf','simulink/Continuous/Transfer Fcn', 'ss','simulink/Continuous/State-Space', ...
             'tows','simulink/Sinks/To Workspace', 'scope','simulink/Sinks/Scope', ...
             'term','simulink/Sinks/Terminator', 'in','simulink/Sources/In1', ...
             'out','simulink/Sinks/Out1', 'sub','simulink/Ports & Subsystems/Subsystem');
pos = @(c, r) [60+140*c, 40+70*r, 60+140*c+60, 40+70*r+34];
tall = [0 0 -50 60];  narrow = [0 0 -30 0];

% ---------- superblock 1: Autopilot ----------
AP = [mdl '/Autopilot'];
add_block(lib.sub, AP, 'Position', [420 100 580 340]);  emptySub(AP);
a = @(lb, n, ps, varargin) add_block(lb, [AP '/' n], 'Position', ps, varargin{:});
a(lib.in, 'h_cmd',   pos(0,0)+narrow);
a(lib.in, 'V_cmd',   pos(0,6)+narrow);
a(lib.in, 'psi_cmd', pos(0,9)+narrow);
a(lib.in, 'Measured state [V alpha theta q h beta phi p r psi]', pos(0,4)+narrow);
a(lib.demux, 'Sensors', pos(1,4)+[0 0 -50 200], 'Outputs','10');
% longitudinal
a(lib.sum,  'Altitude error', pos(2,0)+narrow, 'Inputs','+-');
a(lib.gain, 'K_h', pos(3,0), 'Gain','Kh');
a(lib.sum,  'Pitch error', pos(4,0)+narrow, 'Inputs','+-');
a(lib.gain, 'K_P', pos(5,0), 'Gain','KP');
a(lib.gain, 'K_I', pos(5,1), 'Gain','KI');
a(lib.int,  'Pitch integral', pos(6,1));
a(lib.sum,  'PI sum', pos(7,0)+narrow, 'Inputs','++');
a(lib.gain, 'Nose-up sign', pos(8,0), 'Gain','-1');
a(lib.gain, 'K_alpha', pos(6,3), 'Gain','Ka');
a(lib.gain, 'K_q', pos(6,4), 'Gain','Kq');
a(lib.sum,  'Elevator sum', pos(9,2)+[0 0 -30 30], 'Inputs','+++');
a(lib.sum,  'Speed error', pos(2,6)+narrow, 'Inputs','+-');
a(lib.gain, 'K_V', pos(3,5), 'Gain','KV');
a(lib.gain, 'K_IV', pos(3,7), 'Gain','KIV');
a(lib.int,  'Speed integral', pos(4,7));
a(lib.sum,  'Thrust sum', pos(5,6)+narrow, 'Inputs','++');
% lateral
a(lib.sum,  'Heading error', pos(2,9)+narrow, 'Inputs','+-');
a(lib.gain, 'K_psi', pos(3,9), 'Gain','Kpsi');
a(lib.sum,  'Bank error', pos(4,9)+narrow, 'Inputs','+-');
a(lib.gain, 'K_phi', pos(5,9), 'Gain','Kphi');
a(lib.gain, 'K_p (roll damping)', pos(5,10), 'Gain','Kp_roll');
a(lib.sum,  'Aileron sum', pos(7,9)+narrow, 'Inputs','-+');
a(lib.tf,   'Washout', pos(5,11), 'Numerator','[tau_w 0]', 'Denominator','[tau_w 1]');
a(lib.gain, 'K_r', pos(7,11), 'Gain','Kr');
a(lib.term, 'unused beta', pos(2,11)+[0 0 -40 -14]);
a(lib.mux,  'Controls', pos(10,5)+[0 0 -50 160], 'Inputs','4');
a(lib.out,  'Controls [T de da dr]', pos(11,6)+narrow);
la = @(x, y) add_line(AP, x, y, 'autorouting', 'smart');
la('Measured state [V alpha theta q h beta phi p r psi]/1','Sensors/1');
% Sensors outputs: 1 V, 2 alpha, 3 theta, 4 q, 5 h, 6 beta, 7 phi, 8 p, 9 r, 10 psi
la('h_cmd/1','Altitude error/1');       la('Sensors/5','Altitude error/2');
la('Altitude error/1','K_h/1');         la('K_h/1','Pitch error/1');
la('Sensors/3','Pitch error/2');
la('Pitch error/1','K_P/1');            la('Pitch error/1','K_I/1');
la('K_I/1','Pitch integral/1');         la('K_P/1','PI sum/1');
la('Pitch integral/1','PI sum/2');      la('PI sum/1','Nose-up sign/1');
la('Nose-up sign/1','Elevator sum/1');
la('Sensors/2','K_alpha/1');            la('K_alpha/1','Elevator sum/2');
la('Sensors/4','K_q/1');                la('K_q/1','Elevator sum/3');
la('V_cmd/1','Speed error/1');          la('Sensors/1','Speed error/2');
la('Speed error/1','K_V/1');            la('Speed error/1','K_IV/1');
la('K_IV/1','Speed integral/1');        la('K_V/1','Thrust sum/1');
la('Speed integral/1','Thrust sum/2');
la('psi_cmd/1','Heading error/1');      la('Sensors/10','Heading error/2');
la('Heading error/1','K_psi/1');        la('K_psi/1','Bank error/1');
la('Sensors/7','Bank error/2');
la('Bank error/1','K_phi/1');           la('K_phi/1','Aileron sum/1');
la('Sensors/8','K_p (roll damping)/1'); la('K_p (roll damping)/1','Aileron sum/2');
la('Sensors/9','Washout/1');            la('Washout/1','K_r/1');
la('Sensors/6','unused beta/1');
la('Thrust sum/1','Controls/1');        la('Elevator sum/1','Controls/2');
la('Aileron sum/1','Controls/3');       la('K_r/1','Controls/4');
la('Controls/1','Controls [T de da dr]/1');

% ---------- superblock 2: F-16 linear model (2d) ----------
PL = [mdl '/F-16 linear model (2d)'];
add_block(lib.sub, PL, 'Position', [700 100 860 340]);  emptySub(PL);
b = @(lb, n, ps, varargin) add_block(lb, [PL '/' n], 'Position', ps, varargin{:});
b(lib.in,  'Controls [T de da dr]', pos(0,2)+narrow);
b(lib.demux, 'Split controls', pos(1,1)+[0 0 -50 140], 'Outputs','4');
b(lib.tf,  'Elevator servo', pos(2,1), 'Numerator','20.2', 'Denominator','[1 20.2]');
b(lib.tf,  'Aileron servo',  pos(2,2), 'Numerator','20.2', 'Denominator','[1 20.2]');
b(lib.tf,  'Rudder servo',   pos(2,3), 'Numerator','20.2', 'Denominator','[1 20.2]');
b(lib.mux, 'Plant inputs', pos(3,1)+[0 0 -50 140], 'Inputs','4');
b(lib.ss,  'F-16 linear (lon + lat + h + psi)', pos(4,1)+[0 0 40 70], 'A','A_full', 'B','B_full', ...
           'C','C_full', 'D','zeros(10,4)');
b(lib.out, 'State [V alpha theta q h beta phi p r psi]', pos(6,2)+narrow);
lp = @(x, y) add_line(PL, x, y, 'autorouting', 'smart');
lp('Controls [T de da dr]/1','Split controls/1');
lp('Split controls/1','Plant inputs/1');       % thrust: no actuator in the linear model
lp('Split controls/2','Elevator servo/1');     lp('Elevator servo/1','Plant inputs/2');
lp('Split controls/3','Aileron servo/1');      lp('Aileron servo/1','Plant inputs/3');
lp('Split controls/4','Rudder servo/1');       lp('Rudder servo/1','Plant inputs/4');
lp('Plant inputs/1','F-16 linear (lon + lat + h + psi)/1');
lp('F-16 linear (lon + lat + h + psi)/1','State [V alpha theta q h beta phi p r psi]/1');

% ---------- top level ----------
add_block(lib.step, [mdl '/h_cmd'],   'Time','0', 'Before','0', 'After','h_step',   'Position',[200 110 240 140]);
add_block(lib.step, [mdl '/V_cmd'],   'Time','0', 'Before','0', 'After','V_step',   'Position',[200 200 240 230]);
add_block(lib.step, [mdl '/psi_cmd'], 'Time','0', 'Before','0', 'After','psi_step', 'Position',[200 290 240 320]);
add_block(lib.mux,  [mdl '/Log'], 'Inputs','2', 'Position',[940 300 945 380]);
add_block(lib.tows, [mdl '/cl_out'], 'VariableName','cl_out', 'SaveFormat','Array', 'Position',[1000 325 1080 355]);
add_block(lib.scope, [mdl '/Scope'], 'Position',[940 160 980 200]);
lt = @(x, y) add_line(mdl, x, y, 'autorouting', 'smart');
lt('h_cmd/1','Autopilot/1');  lt('V_cmd/1','Autopilot/2');  lt('psi_cmd/1','Autopilot/3');
lt('Autopilot/1','F-16 linear model (2d)/1');
lt('F-16 linear model (2d)/1','Autopilot/4');                    % full state fed back
lt('F-16 linear model (2d)/1','Log/1');   lt('Autopilot/1','Log/2');
lt('Log/1','cl_out/1');                    lt('F-16 linear model (2d)/1','Scope/1');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end         % tidy layout
save_system(mdl, mdlFile);
fprintf('Model built: superblocks "Autopilot" and "F-16 linear model (2d)".\n');
try
    print(['-s' mdl], '-dpng', fullfile(figDir, 'step3e_diagram.png'));
    print(['-s' AP],  '-dpng', fullfile(figDir, 'step3e_autopilot_inside.png'));
catch
end

%% 3-4. Two runs, each checked against lsim of the design models
CLlon = S2.CL;                                        % outputs: h, V, theta, alpha, de, thrust
[Al,Bl,Cl,Dl] = buildLat(S1.A_lat, S1.B_lat, P.Kr, P.Kp_roll, P.Kphi, P.Kpsi, tau, P.tau_w);
CLlat = ss(Al,Bl,Cl,Dl);                              % outputs: beta, phi, p, r, psi, da, dr
runs = {'Climbing turn: +330 ft and +10 deg heading, constant speed', 330, 0, 10;
        'Speed step: +33 ft/s, altitude and heading held', 0, 33, 0};
t = (0:0.01:Tend)';
fprintf('\n===== STEP 3e: Simulink (linear autopilot + linear F-16) vs lsim =====\n');
res = struct();
for k = 1:2
    [name, hs, vs, ps] = runs{k,:};
    assignin('base','h_step',hs);  assignin('base','V_step',vs);  assignin('base','psi_step',ps);
    out = sim(mdl);
    [tS, iu] = unique(out.tout);  Y = out.get('cl_out');  Y = interp1(tS, Y(iu,:), t);
    % Y columns: 1 V 2 alpha 3 theta 4 q 5 h 6 beta 7 phi 8 p 9 r 10 psi 11 T 12 de 13 da 14 dr
    ylon = lsim(CLlon, repmat([hs vs], numel(t), 1), t);
    ylat = lsim(CLlat, ps*ones(numel(t),1), t);
    sim12 = [Y(:,5) Y(:,1) Y(:,3) Y(:,2) Y(:,12) Y(:,11) Y(:,10) Y(:,7) Y(:,6) Y(:,9) Y(:,13) Y(:,14)];
    ref12 = [ylon(:,1) ylon(:,2) ylon(:,3) ylon(:,4) ylon(:,5) ylon(:,6) ...
             ylat(:,5) ylat(:,2) ylat(:,1) ylat(:,4) ylat(:,6) ylat(:,7)];
    d = max(abs(sim12 - ref12), [], 1);
    fprintf('\nRun %d: %s\n', k, name);
    if hs ~= 0
        ih = stepinfo(Y(:,5), t, hs, 'SettlingTimeThreshold', 0.05);
        fprintf('  altitude: overshoot %.3f %%, settling (5%%) %.3f s, final %.3f ft\n', ih.Overshoot, ih.SettlingTime, Y(end,5));
    end
    if ps ~= 0
        ip = stepinfo(Y(:,10), t, ps, 'SettlingTimeThreshold', 0.05);
        fprintf('  heading : overshoot %.3f %%, settling (5%%) %.3f s, final %.3f deg; bank max %.3f deg, sideslip max %.3f deg\n', ...
                ip.Overshoot, ip.SettlingTime, Y(end,10), max(abs(Y(:,7))), max(abs(Y(:,6))));
    end
    if vs ~= 0
        iv = stepinfo(Y(:,1), t, vs, 'SettlingTimeThreshold', 0.05);
        fprintf('  speed   : overshoot %.3f %%, settling (5%%) %.3f s, final %.3f ft/s\n', iv.Overshoot, iv.SettlingTime, Y(end,1));
    end
    if vs == 0, fprintf('  speed held within %.3f ft/s of trim\n', max(abs(Y(:,1)))); end
    fprintf('  largest difference Simulink vs lsim (all 12 signals): %.2e\n', max(d));
    res(k).name = name; res(k).t = t; res(k).Y = Y; res(k).sim12 = sim12; res(k).ref12 = ref12; res(k).maxdiff = d;
    plotRun(sprintf('Step3e run %d', k), t, sim12, ref12, {'Simulink (3e)','lsim (design)'}, ...
            sprintf('Step 3e, run %d: %s', k, name), figDir, sprintf('step3e_run%d', k));
end
save(fullfile(figDir, 'step3e_results.mat'), 'res', 'P');
fprintf('\nModel saved: %s\nFigures saved in %s\n', mdlFile, figDir);
open_system(mdl);

%% ===== Local functions =====
function emptySub(sub)
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']);  delete_block([sub '/Out1']);
end
function [Am,Bm,Cm,Dm] = buildLat(A,B,Kr,Kp,Kphi,Kpsi,tau,tau_w)
% Lateral design model (same as F16_step3_lateral.m, heading-hold mode).
% States: beta phi p r (rad), aileron servo, rudder servo (deg), washout w, psi (rad)
% Input psi_cmd (deg). Outputs: beta phi p r psi (deg, deg/s), da, dr (deg)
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