function run_simulink_checks(rebuild)
if nargin==0,rebuild=true;end
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);addpath(folder);addpath(fullfile(folder,'legacy'));
s=load(fullfile(root,'results/design.mat'));d=s.d;c=s.c;
if rebuild,build_simulink_models(d,c);else,assignin('base','d',d);assignin('base','c',c);end
old=pwd;restore=onCleanup(@()cd(old));cd(fullfile(folder,'legacy'));
names={'F16_Linear_Autopilot','F16_Nonlinear_Autopilot','F16_Russell_Comparison','F16_Russell_Comparison','F16_Russell_Comparison'};
keys={'F16_Linear_Autopilot','F16_Nonlinear_Autopilot','F16_Russell_Comparison','Circle_Simulink','Rectangle_Simulink'};e=struct;
for j=1:5
 c=s.c;c.name='step';T=120;baseline='step';
 if j==1,baseline='step_linear';elseif j==4,c.name='circle';T=360;baseline='circle';elseif j==5,c.name='rectangle';T=580;baseline='rectangle';end
 assignin('base','c',c);assignin('base','d',d);
 fprintf('Simulating %s for %g s...\n',keys{j},T);tic;
 out=sim(fullfile(folder,[names{j} '.slx']),'StopTime',num2str(T));
 xx=out.sim_states;uu=out.sim_actuators;rr=out.sim_references;cmd=out.sim_commands;
 t=(0:c.Ts:T)';
 r=struct('name',c.name,'linear',j==1,'t',t,'x',interp1(xx.time,xx.signals.values,t),'u',interp1(uu.time,uu.signals.values,t),'cmd',interp1(cmd.time,cmd.signals.values,t,'previous'),'ref',interp1(rr.time,rr.signals.values,t,'previous'),'config',c,'z',zeros(numel(t),3));
 m=f16_metrics(r,d);save(fullfile(root,'results',[keys{j} '.mat']),'r','m');
 b=load(fullfile(root,'results',[baseline '.mat']));
 v=struct('altitude_max_difference_m',max(abs(r.x(:,3)-b.r.x(:,3)))*.3048,'speed_max_difference_ms',max(abs(r.x(:,7)-b.r.x(:,7)))*.3048,'bank_max_difference_deg',max(abs(rad2deg(r.x(:,4)-b.r.x(:,4)))),'duration_wall_s',toc);
 assert(v.altitude_max_difference_m<1 && v.speed_max_difference_ms<.1 && v.bank_max_difference_deg<.1,'F16:Simulink','MATLAB/Simulink comparison exceeds tolerance');
 e.(keys{j})=v;disp(v);close_system(names{j},0);
end
f=fopen(fullfile(root,'results/simulink_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
end
