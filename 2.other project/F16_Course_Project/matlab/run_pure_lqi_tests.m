function run_pure_lqi_tests(withSimulink)
% Explicit outline e/f comparison, with no nonlinear outer guidance active.
if nargin==0,withSimulink=true;end
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);addpath(folder);addpath(fullfile(folder,'legacy'));
s=load(fullfile(root,'results/design.mat'));d=s.d;c=s.c;c.name='inner_step';c.backend='mex';
old=pwd;restore=onCleanup(@()cd(old));cd(fullfile(folder,'legacy'));e=struct;
for j=1:2
 islin=j==1;r=f16_simulate(d,c,120,islin);m=f16_metrics(r,d);
 m.final_bank_error_deg=rad2deg(r.x(end,4)-r.ref(end,3));
 assert(abs(m.final_altitude_error_m)<1 && abs(m.final_speed_error_ms)<.1 && abs(m.final_bank_error_deg)<.1,'F16:PureLQI','Inner-loop step tracking failed');
 assert(m.command_saturation_fraction==0,'F16:PureLQI','Pure linear-controller test must have no command saturation');
 export_result(r,m,root);key='nonlinear';if islin,key='linear';end
 e.(key)=struct('final_altitude_error_m',m.final_altitude_error_m,'final_speed_error_ms',m.final_speed_error_ms,'final_bank_error_deg',m.final_bank_error_deg,'command_saturation_fraction',m.command_saturation_fraction);
 if withSimulink
  model='F16_Russell_Comparison';if islin,model='F16_Linear_Autopilot';end
  assignin('base','d',d);assignin('base','c',c);out=sim(fullfile(folder,[model '.slx']),'StopTime','120');xx=out.sim_states;
  xs=interp1(xx.time,xx.signals.values,r.t);
  e.(key).simulink_altitude_max_difference_m=max(abs(xs(:,3)-r.x(:,3)))*.3048;
  e.(key).simulink_bank_max_difference_deg=max(abs(rad2deg(xs(:,4)-r.x(:,4))));
  assert(e.(key).simulink_altitude_max_difference_m<1 && e.(key).simulink_bank_max_difference_deg<.1,'F16:PureLQI','Simulink inner-loop comparison failed');close_system(model,0);
 end
 disp(e.(key));
end
e.outer_guidance_active=false;e.unchanged_gains=true;e.status='PASS';
f=fopen(fullfile(root,'results/pure_lqi_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
fprintf('Pure fixed LQI e/f comparisons PASS.\n');
end
