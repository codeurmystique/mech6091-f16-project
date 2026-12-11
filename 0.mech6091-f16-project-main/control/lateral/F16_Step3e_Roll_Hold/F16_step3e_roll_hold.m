function outDir = F16_step3e_roll_hold(projectRoot, resultsRoot)
% MECH 6091 Step 3e. Simulate a +5 degree bank command on the linear plant.
% Save this file under control/lateral and call F16_step3e_roll_hold.
% Alternatively pass the project root, and optionally an output directory.
if nargin < 1
    projectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
if nargin < 2
    resultsRoot = fullfile(projectRoot,'figures','step3e');
end
s = load(fullfile(projectRoot,'figures','step2d','step2d_results.mat'), ...
    'A_lat','B_lat','xu','alt_ft','vel_fps','fidelity');
assert(s.fidelity == 1 && s.alt_ft == 10000 && s.vel_fps == 600, ...
    'This experiment expects the HIFI 10000 ft, 600 ft/s trim.');
A = s.A_lat; B = s.B_lat;
Cphi = [0 1 0 0];                 % [beta phi p r], radians and rad/s
servoRate = 20.2;                  % actuator rate constant (1/s)
commandDeg = 5; stepTime = 1; stopTime = 30; dt = 0.01;

% Integral state z = integral(phi_ref - phi) in rad*s.
% Design weights use representative deviations, not course requirements.
Q = diag(1 ./ deg2rad([3 5 20 10 4]).^2);
R = diag(1 ./ [4 4].^2);           % increments of surface command in deg
Ai = [A zeros(4,1); -Cphi 0]; Bi = [B; zeros(1,2)];
K = lqr(Ai,Bi,Q,R);
Kx = K(:,1:4); Ki = K(:,5);
% Closed-loop ordering [four aircraft states; two servo states; integral].
Acl = [A B zeros(4,1);
       -servoRate*Kx -servoRate*eye(2) -servoRate*Ki;
       -Cphi zeros(1,2) 0];
poles = eig(Acl);
assert(all(real(poles)<0),'Closed loop including the surface servos is unstable.');

mdl = 'F16_step3e_linear_roll';
assert(~bdIsLoaded(mdl), ...
    'Save and close the already open F16_step3e_linear_roll model before running.');
if ~isfolder(resultsRoot), mkdir(resultsRoot); end
outDir = tempname(resultsRoot);      % separate folder to preserve previous runs
[ok,msg] = mkdir(outDir); assert(ok,'%s',msg);
new_system(mdl);
cleanup = onCleanup(@() close_system(mdl,0)); %#ok<NASGU>
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep',num2str(dt), ...
    'StopTime',num2str(stopTime),'ReturnWorkspaceOutputs','on');
b = @(name) [mdl '/' name];
add_block('simulink/Sources/Step',b('Bank reference rad'),'Time','1','Before','0', ...
    'After',mat2str(deg2rad(commandDeg),17),'Position',[40 65 100 100]);
add_block('simulink/Signal Routing/Mux',b('Reference and states'), ...
    'Inputs','2','Position',[170 60 175 155]);
% Reusable controller. Input [reference(rad); beta; phi; p; r], output
% [aileron; rudder] increments in degrees. Its single internal state is z.
addSS('Roll hold LQI',0,[1 -Cphi],-Ki,[zeros(2,1) -Kx],[230 70 355 125]);
addSS('Surface servos',-servoRate*eye(2),servoRate*eye(2),eye(2), ...
    zeros(2),[412 70 533 125]);
addSS('Lateral aircraft',A,B,eye(4),zeros(4,2),[597 70 718 125]);
wire('Bank reference rad/1','Reference and states/1');
wire('Lateral aircraft/1','Reference and states/2');
wire('Reference and states/1','Roll hold LQI/1');
wire('Roll hold LQI/1','Surface servos/1');
wire('Surface servos/1','Lateral aircraft/1');
logSignal('Roll hold LQI','commands',[360 215 472 245]);
logSignal('Surface servos','surfaces',[530 185 630 215]);
logSignal('Lateral aircraft','states',[777 75 872 107]);
save_system(mdl,fullfile(outDir,[mdl '.slx']));
o = sim(mdl);
t = o.states.Time(:); x = o.states.Data;
u = o.commands.Data; delta = o.surfaces.Data;
phi = rad2deg(x(:,2)); ref = commandDeg*(t>=stepTime);
% Independent matrix calculation using a step from the same instant.
active = t>=stepTime;
refSystem = ss(Acl,[zeros(6,1);1],[Cphi zeros(1,3)],0);
analytic = commandDeg*step(refSystem,t(active)-stepTime);
checkDeg = max(abs(phi(active)-analytic(:)));
assert(checkDeg<0.01,'Bank trace differs from the state-space check by >=0.01 deg.');

ta = t(active)-stepTime; ph = phi(active);
rise = crossing(ta,ph,0.9*commandDeg)-crossing(ta,ph,0.1*commandDeg);
overshoot = 100*max(0,max(ph)-commandDeg)/commandDeg;
outside = find(abs(ph-commandDeg)>0.02*commandDeg,1,'last');
settling = 0;
if ~isempty(outside)
    if outside==numel(ta), settling=NaN; else, settling=ta(outside+1); end
end
finalError = commandDeg-mean(phi(t>=stopTime-1));
metrics = table(rise,overshoot,settling,finalError,checkDeg,'VariableNames', ...
    {'Rise_s','Overshoot_pct','Settling2pct_s','Final1sError_deg','MatrixCheck_deg'});
surfaceTrim = reshape(s.xu(15:16),1,2);
peakCommand = max(abs(u+surfaceTrim),[],1);
peakApplied = max(abs(delta+surfaceTrim),[],1);
disp(metrics); fprintf('Peak absolute applied aileron/rudder: %.4f / %.4f deg\n',peakApplied);
writetable(metrics,fullfile(outDir,'tracking_metrics.csv'));
save(fullfile(outDir,'step3e_roll_hold.mat'),'s','Kx','Ki','Q','R','Cphi','poles', ...
    'servoRate','commandDeg','stepTime','stopTime','dt','t','x','phi','ref', ...
    'u','delta','metrics','peakApplied','peakCommand');
fig = figure('Visible','off','Renderer','painters','Color','w','Position',[80 60 900 650]);
figCleanup = onCleanup(@() close(fig)); %#ok<NASGU>
subplot(2,1,1); plot(t,ref,'k--',t,phi,'b','LineWidth',1.5); grid on
ylabel('Bank (deg)'); legend('Command','Linear response','Location','southeast');
title('Step 3e: linear bank hold at 10,000 ft and 600 ft/s');
subplot(2,1,2); plot(t,delta,'LineWidth',1.3); grid on
ylabel('Deflection from trim (deg)'); xlabel('Time (s)');
legend('Aileron','Rudder','Location','best');
print(fig,fullfile(outDir,'step3e_roll_response.png'),'-dpng','-r180');
fprintf('Step 3e files saved in %s\n',outDir);

    function addSS(name,a,bb,c,d,pos)
        add_block('simulink/Continuous/State-Space',b(name),'A',mat2str(a,17), ...
            'B',mat2str(bb,17),'C',mat2str(c,17),'D',mat2str(d,17), ...
            'X0','0','Position',pos);
    end
    function wire(from,to)
        add_line(mdl,from,to,'autorouting','on');
    end
    function logSignal(from,name,pos)
        add_block('simulink/Sinks/To Workspace',b(name),'VariableName',name, ...
            'SaveFormat','Timeseries','Position',pos);
        wire([from '/1'],[name '/1']);
    end
end

function tc = crossing(t,y,level)
k = find(y>=level,1);
if isempty(k), tc=NaN; return; end
if k==1, tc=t(1); return; end
tc = t(k-1)+(level-y(k-1))*(t(k)-t(k-1))/(y(k)-y(k-1));
end
