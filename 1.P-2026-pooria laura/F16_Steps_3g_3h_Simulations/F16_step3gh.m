function outDir=F16_step3gh(projectRoot,baselineDir,resultsRoot)
% MECH 6091. Reproduce the Step 3g/3h tests from a saved Step 3f model.
% Pass the project directory and the folder with F16_step3f_nonlinear_bank.mdl.
if nargin<3, resultsRoot=fullfile(projectRoot,'figures','step3h'); end
if ~isfolder(resultsRoot), mkdir(resultsRoot); end
outDir=tempname(resultsRoot); mkdir(outDir);
base=load(fullfile(baselineDir,'step3f_results.mat'));
lin=base.lin; dt=lin.dt;
assert(lin.commandDeg==5 && lin.s.fidelity==1 && lin.stopTime==30 && dt==0.01);
pkg=fullfile(projectRoot,'course_model');
prev=pwd; oldpath=path; back=onCleanup(@()restore(prev,oldpath)); %#ok<NASGU>
addpath(pkg); cd(pkg);
mdl='F16_step3h_measurement_test';
assert(~bdIsLoaded(mdl),'Close the previous measurement-test model.');
modelFile=fullfile(outDir,[mdl '.mdl']);
copyfile(fullfile(baselineDir,'F16_step3f_nonlinear_bank.mdl'),modelFile);
load_system(modelFile); finish=onCleanup(@()close_system(mdl,0)); %#ok<NASGU>
b=@(n)[mdl '/' n];
delete_line(mdl,'Subtract trim/1','Roll inputs/2');
add_block('simulink/Sources/From Workspace',b('Sensor noise'),'VariableName','sensorNoise', ...
    'Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime',num2str(dt), ...
    'Position',[320 750 425 780]);
add_block('simulink/Math Operations/Sum',b('Noisy measurement'),'Inputs','++','Position',[480 730 510 765]);
% Four parallel first-order measurement filters in continuous time.
tauFilter=0.05; nf=eye(4)/tauFilter;
add_block('simulink/Continuous/State-Space',b('Measurement filter'), ...
    'A',mat2str(-nf),'B',mat2str(nf),'C','eye(4)','D','zeros(4)','X0','0', ...
    'Position',[550 695 680 732]);
add_block('simulink/Sources/Constant',b('Use filter'),'Value','useFilter','Position',[550 750 630 780]);
add_block('simulink/Signal Routing/Switch',b('Measurement selection'), ...
    'Criteria','u2 >= Threshold','Threshold','0.5','Position',[720 715 760 795]);
edges={'Subtract trim/1','Noisy measurement/1';'Sensor noise/1','Noisy measurement/2'; ...
    'Noisy measurement/1','Measurement filter/1';'Measurement filter/1','Measurement selection/1'; ...
    'Use filter/1','Measurement selection/2';'Noisy measurement/1','Measurement selection/3'; ...
    'Measurement selection/1','Roll inputs/2'};
for i=1:size(edges,1), add_line(mdl,edges{i,1},edges{i,2},'autorouting','on'); end
addLog('Step 3e roll LQI','cmdLog',[830 580 915 610]);
cockpit=find_system(mdl,'SearchDepth',1,'RegExp','on','Name','^Pilot');
addLog(get_param(cockpit{1},'Name'),'appliedLog',[840 630 930 665]);
t=base.t(:); ws=get_param(mdl,'ModelWorkspace');
assignin(ws,'sensorNoise',[t zeros(numel(t),4)]); assignin(ws,'useFilter',0); assignin(ws,'stepDeg',5);
set_param(b('Bank reference rad'),'After','stepDeg*pi/180');
save_system(mdl,modelFile);
% Chosen sensitivity-test standard deviations, in deg, deg, deg/s, deg/s.
sigma=[0.05 0.10 0.20 0.20]; seeds=101:105;
rows={}; logData=struct([]); originalRng=rng; resetRng=onCleanup(@()rng(originalRng)); %#ok<NASGU>
for amp=[5 2.5 10]
    runCase(amp,0,0,zeros(numel(t),4));
end
runCase(5,0,1,zeros(numel(t),4));
for seed=seeds
    rng(seed,'twister'); noise=randn(numel(t),4).*deg2rad(sigma);
    runCase(5,seed,0,noise); runCase(5,seed,1,noise);
end
metrics=cell2table(rows,'VariableNames',{'Step_deg','Seed','Filter','Rise_s','Overshoot_pct', ...
    'Settling_s','BankRMSE_deg','AilCmdTV_deg_s','RudCmdTV_deg_s','LinearGap_deg', ...
    'MaxSpeedDev_ft_s','PeakAil_deg','PeakRud_deg','PeakAilRate_deg_s','PeakRudRate_deg_s'});
save(fullfile(outDir,'step3h_histories.mat'),'logData','t','metrics','seeds','sigma','tauFilter');
writetable(metrics,fullfile(outDir,'step3h_metrics.csv')); disp(metrics);
% Export per-run histories with unambiguous units.
for j=1:numel(logData)
    d=logData(j); T=table(t,d.ref,d.phi,d.V,d.cmd(:,1),d.cmd(:,2),d.applied(:,1),d.applied(:,2), ...
       'VariableNames',{'Time_s','Command_deg','TrueBank_deg','Speed_ft_s','AilCmdFromTrim_deg', ...
       'RudCmdFromTrim_deg','AilApplied_deg','RudApplied_deg'});
    writetable(T,fullfile(outDir,sprintf('step%g_seed%d_filter%d.csv',d.amp,d.seed,d.filter)));
end
    function runCase(amp,seed,useFilter,noise)
        assignin(ws,'stepDeg',amp); assignin(ws,'sensorNoise',[t noise]); assignin(ws,'useFilter',useFilter);
        o=sim(mdl); state=o.stateLog.Data; cmd=o.cmdLog.Data; applied=o.appliedLog.Data(:,3:4);
        assert(max(abs(o.stateLog.Time-t))<1e-8 && max(abs(o.cmdLog.Time-t))<1e-8 && max(abs(o.appliedLog.Time-t))<1e-8);
        assert(all(isfinite([state(:);cmd(:);applied(:)])));
        phi=rad2deg(state(:,4)); V=state(:,7);
        if amp==5 && seed==0 && useFilter==0
            fprintf('Baseline reproduction: bank %.3g deg, airspeed %.3g ft/s\n', ...
                max(abs(phi-base.bank)), max(abs(V-base.V)));
            assert(max(abs(phi-base.bank))<1e-5 && max(abs(V-base.V))<1e-5);
        end
        idx=t>=lin.stepTime; y=phi(idx); time=t(idx)-lin.stepTime; ref=amp*(t>=lin.stepTime);
        rise=cross(time,y,0.9*amp)-cross(time,y,0.1*amp);
        last=find(abs(y-amp)>0.02*amp,1,'last'); ts=0;
        if ~isempty(last), if last==numel(y), ts=NaN; else, ts=time(last+1); end, end
        late=t>=10; tv=sum(abs(diff(cmd(late,:),1,1)),1)/(t(end)-10);
        rmsBank=sqrt(mean((phi(late)-amp).^2));
        gap=max(abs(y-(amp/lin.commandDeg)*lin.phi(idx)));
        peak=max(abs(applied),[],1); rates=max(abs(diff(applied,1,1)/dt),[],1);
        rows(end+1,:)={amp,seed,useFilter,rise,100*max(0,max(y)-amp)/amp,ts,rmsBank, ...
            tv(1),tv(2),gap,max(abs(V-600)),peak(1),peak(2),rates(1),rates(2)};
        d=struct('amp',amp,'seed',seed,'filter',useFilter,'ref',ref,'phi',phi,'V',V,'cmd',cmd,'applied',applied);
        if isempty(logData), logData=d; else, logData(end+1)=d; end
    end
    function addLog(src,n,pos)
        add_block('simulink/Sinks/To Workspace',b(n),'VariableName',n,'SaveFormat','Timeseries', ...
            'Decimation','1','MaxDataPoints','inf','SampleTime','-1','Position',pos);
        ph=get_param(b(strrep(src,'/','//')),'PortHandles'); dest=get_param(b(n),'PortHandles');
        add_line(mdl,ph.Outport(1),dest.Inport,'autorouting','on');
    end
end
function t0=cross(t,y,v)
j=find(y>=v,1);
if isempty(j), t0=NaN; elseif j==1, t0=t(1);
else, t0=t(j-1)+(v-y(j-1))*(t(j)-t(j-1))/(y(j)-y(j-1)); end
end
function restore(p,oldpath)
cd(p); path(oldpath);
end
