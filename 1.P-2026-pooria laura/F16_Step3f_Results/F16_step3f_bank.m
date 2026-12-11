function outDir = F16_step3f_bank(projectRoot,step3eFile,resultsRoot)
% Run Step 3f with the course nonlinear plant and an existing Step 3e run.
% Example: outDir = F16_step3f_bank(projectRoot,fullfile(out3e,'step3e_roll_hold.mat'));
if nargin<2 || isempty(step3eFile)
    files = dir(fullfile(projectRoot,'figures','step3e','**','step3e_roll_hold.mat'));
    assert(numel(files)==1,'Pass the specific Step 3e MAT-file as argument 2.');
    step3eFile = fullfile(files.folder,files.name);
end
if nargin<3, resultsRoot = fullfile(projectRoot,'figures','step3f'); end
lin = load(step3eFile);
xu = lin.s.xu(:); ix=[9 4 10 12];
assert(lin.s.fidelity==1 && lin.s.vel_fps==600 && lin.s.alt_ft==10000);
assert(lin.commandDeg==5 && lin.stepTime==1 && lin.stopTime==30);
if ~isfolder(resultsRoot), mkdir(resultsRoot); end
[~,id]=fileparts(tempname);
outDir=fullfile(resultsRoot,['step3f_' id]); mkdir(outDir);
pkg=fullfile(projectRoot,'course_model');
previous=pwd; oldpath=path; restore=onCleanup(@() restorePaths(previous,oldpath)); %#ok<NASGU>
addpath(pkg); cd(pkg); % nlplant reads its aerodynamic tables from this directory
mdl='F16_step3f_nonlinear_bank';
assert(~bdIsLoaded(mdl),'Close the previously opened Step 3f model before running.');
% Work on a fresh copy of the supplied model.
modelFile=fullfile(outDir,[mdl '.mdl']);
copyfile(fullfile(pkg,'F16Block.mdl'),modelFile);
load_system(modelFile);
cleanup=onCleanup(@() close_system(mdl,0)); %#ok<NASGU>
ws=get_param(mdl,'ModelWorkspace');
assignin(ws,'trim_state',xu(1:12)); assignin(ws,'trim_thrust',xu(13));
assignin(ws,'trim_control',xu(14:16)); assignin(ws,'dLEF',xu(17));
assignin(ws,'fi_flag_Simulink',1); assignin(ws,'delta_T',lin.dt);
for surface={'Ele','Ail','Rud'}
    for k=1:3, assignin(ws,sprintf('Dis%s_%d',surface{1},k),0); end
end
set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep',num2str(lin.dt), ...
    'StopTime',num2str(lin.stopTime),'ReturnWorkspaceOutputs','on','SimulationMode','normal');
% The legacy flap block links to the aileron library actuator. Override its
% initial state locally to dLEF; keep the supplied flap dynamics and schedule.
flap=[mdl '/Leading Edge Flap/' sprintf('LEF\nActuator')];
set_param(flap,'LinkStatus','inactive');
fi=find_system(flap,'LookUnderMasks','all','BlockType','Integrator');
assert(numel(fi)==1,'Unexpected flap actuator structure.');
set_param(fi{1},'InitialCondition','dLEF');

cockpit=find_system(mdl,'SearchDepth',1,'RegExp','on','Name','^Pilot');
cockpit=cockpit{1}; cp=get_param(cockpit,'PortHandles');
assert(isempty(cp.Inport));
add_block('built-in/Inport',[cockpit '/Roll control increments'],'Position',[20 460 55 480]);
add_block('simulink/Signal Routing/Demux',[cockpit '/Split roll increments'], ...
    'Outputs','2','Position',[105 448 110 507]);
add_line(cockpit,'Roll control increments/1','Split roll increments/1','autorouting','on');
for k=1:2
    sums={'Sum2','Sum3'}; disturbances={'Aileron Disturbance','Rudder Disturbance'};
    dp=get_param([cockpit '/' disturbances{k}],'PortHandles');
    oldLine=get_param(dp.Outport,'Line'); dst=get_param(oldLine,'DstPortHandle');
    assert(isscalar(dst) && strcmp(get_param(get_param(dst,'Parent'),'Name'),sums{k}));
    delete_line(oldLine);
    dp2=get_param([cockpit '/Split roll increments'],'PortHandles');
    add_line(cockpit,dp2.Outport(k),dst,'autorouting','on');
    % The original test doublets are disconnected from the surface commands.
    term=[cockpit '/Unused ' disturbances{k}]; add_block('built-in/Terminator',term);
    tp=get_param(term,'PortHandles'); add_line(cockpit,dp.Outport,tp.Inport,'autorouting','on');
end
stateBlock=find_system(mdl,'SearchDepth',1,'BlockType','Integrator');
assert(numel(stateBlock)==1); ip=get_param(stateBlock{1},'PortHandles');
select=eye(12); select=select(ix,:);
add_block('simulink/Math Operations/Gain',[mdl '/Select beta phi p r'], ...
    'Gain',mat2str(select),'Multiplication','Matrix(K*u)','Position',[220 570 330 615]);
add_block('simulink/Math Operations/Bias',[mdl '/Subtract trim'], ...
    'Bias',mat2str(-xu(ix),17),'Position',[375 570 475 615]);
add_block('simulink/Sources/Step',[mdl '/Bank reference rad'],'Time',num2str(lin.stepTime), ...
    'Before','0','After',mat2str(deg2rad(lin.commandDeg),17),'Position',[400 485 465 520]);
add_block('simulink/Signal Routing/Mux',[mdl '/Roll inputs'],'Inputs','2','Position',[520 495 525 596]);
add_block('simulink/Continuous/State-Space',[mdl '/Step 3e roll LQI'], ...
    'A','0','B',mat2str([1 -lin.Cphi]),'C',mat2str(-lin.Ki,17), ...
    'D',mat2str([zeros(2,1) -lin.Kx],17),'X0','0','Position',[595 505 740 570]);
add_block('simulink/Sinks/To Workspace',[mdl '/Nonlinear state history'], ...
    'VariableName','stateLog','SaveFormat','Timeseries','SampleTime','-1', ...
    'Decimation','1','MaxDataPoints','inf','Position',[290 665 435 700]);
ph=get_param([mdl '/Select beta phi p r'],'PortHandles');
add_line(mdl,ip.Outport,ph.Inport,'autorouting','on');
ph=get_param([mdl '/Nonlinear state history'],'PortHandles');
add_line(mdl,ip.Outport,ph.Inport,'autorouting','on');
add_line(mdl,'Select beta phi p r/1','Subtract trim/1','autorouting','on');
add_line(mdl,'Subtract trim/1','Roll inputs/2','autorouting','on');
add_line(mdl,'Bank reference rad/1','Roll inputs/1','autorouting','on');
add_line(mdl,'Roll inputs/1','Step 3e roll LQI/1','autorouting','on');
cp=get_param(cockpit,'PortHandles'); hp=get_param([mdl '/Step 3e roll LQI'],'PortHandles');
add_line(mdl,hp.Outport,cp.Inport,'autorouting','on');
save_system(mdl,modelFile);
o=sim(mdl);
t=o.stateLog.Time(:); x=o.stateLog.Data;
assert(numel(t)==numel(lin.t) && max(abs(t-lin.t(:)))<1e-8);
assert(all(isfinite(x(:))) && norm(x(1,:)'-xu(1:12),inf)<1e-7);
bank=rad2deg(x(:,4)); V=x(:,7); dV=V-600;
ref=lin.ref(:); linear=lin.phi(:);
[peak,iV]=max(abs(dV)); [bankGap,iB]=max(abs(bank-linear));
M=lin.metrics;
sel=t>=lin.stepTime; tau=t(sel)-lin.stepTime; y=bank(sel); cmd=lin.commandDeg;
rise=crossAt(tau,y,0.9*cmd)-crossAt(tau,y,0.1*cmd);
os=100*max(0,max(y)-cmd)/cmd;
j=find(abs(y-cmd)>0.02*cmd,1,'last'); ts=0;
if ~isempty(j)
    if j==numel(y), ts=NaN; else, ts=tau(j+1); end
end
ef=cmd-mean(bank(t>=lin.stopTime-1));
metrics=table({'Linear';'Nonlinear'},[M.Rise_s;rise],[M.Overshoot_pct;os], ...
    [M.Settling2pct_s;ts],[M.Final1sError_deg;ef],[NaN;peak], ...
    'VariableNames',{'Plant','Rise_s','Overshoot_pct','Settling2pct_s','Final1sError_deg','MaxAbsSpeedDeviation_ft_s'});
writetable(metrics,fullfile(outDir,'tracking_metrics.csv'));
writetable(table(t,ref,linear,bank,'VariableNames',{'Time_s','Command_deg','Linear_deg','Nonlinear_deg'}),fullfile(outDir,'bank_comparison.csv'));
writetable(table(t,V,dV,'VariableNames',{'Time_s','Airspeed_ft_s','Deviation_ft_s'}),fullfile(outDir,'nonlinear_airspeed.csv'));
save(fullfile(outDir,'step3f_results.mat'),'t','x','bank','V','dV','lin','metrics','step3eFile');
disp(metrics); fprintf('Peak |V-600| %.9f ft/s at %.2f s; V %.9f ft/s\n',peak,t(iV),V(iV));
fprintf('Peak bank difference %.9f deg at %.2f s; final V %.9f ft/s\n',bankGap,t(iB),V(end));
f=figure('Visible','off','Color','w','Renderer','painters','Position',[100 100 920 570]);
fc=onCleanup(@() close(f)); %#ok<NASGU>
subplot(2,1,1); stairs(t,ref,'k:','LineWidth',1.6); hold on
plot(t,linear,'Color',[0 .32 .65],'LineWidth',2); plot(t,bank,'--','Color',[.82 .27 .08],'LineWidth',1.5)
grid on; ylabel('Bank angle (deg)'); title('5-degree bank hold at 10,000 ft and 600 ft/s');
legend('Command','Linear (3e)','Nonlinear (3f)','Location','southeast');
subplot(2,1,2); plot(t,bank-linear,'Color',[.34 .21 .52],'LineWidth',1.4); yline(0,':'); grid on
xlabel('Time (s)'); ylabel('Nonlinear - linear (deg)');
print(f,fullfile(outDir,'bank_comparison.png'),'-dpng','-r160');
clf(f); plot(t,V,'Color',[0 .39 .5],'LineWidth',1.8); hold on; yline(600,'k--');
plot(t(iV),V(iV),'o','Color',[.8 .25 .08],'MarkerFaceColor',[.8 .25 .08]); grid on
xlabel('Time (s)'); ylabel('True airspeed (ft/s)'); title('Nonlinear airspeed during bank hold');
legend('Nonlinear airspeed','Trim speed',sprintf('Max. deviation %.4f ft/s at %.2f s',peak,t(iV)),'Location','best');
print(f,fullfile(outDir,'nonlinear_airspeed.png'),'-dpng','-r160');
end
function tc=crossAt(t,y,v)
k=find(y>=v,1);
if isempty(k), tc=NaN; elseif k==1, tc=t(1);
else, tc=t(k-1)+(v-y(k-1))*(t(k)-t(k-1))/(y(k)-y(k-1)); end
end
function restorePaths(p,oldpath)
cd(p); path(oldpath);
end
