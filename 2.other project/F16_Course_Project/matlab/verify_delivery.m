function e=verify_delivery()
% Recompute design and metrics without replacing the delivered simulation data.
% Existing full-duration MATLAB/Simulink runs remain identified as saved evidence.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);
addpath(folder);addpath(fullfile(folder,'legacy'));
s=load(fullfile(root,'results/design.mat'));c=f16_config;
[x,u,trim]=f16_trim(c);[A,B,jac]=f16_linearize(x,u,c);
d=f16_design(A,B,x,u,c);
e.trim_state_max_difference=norm(x-s.d.x0,inf);
e.trim_input_max_difference=norm(u-s.d.u0,inf);
e.A_max_difference=norm(A-s.d.A,inf);
e.B_max_difference=norm(B-s.d.B,inf);
e.gain_max_difference=max(norm(d.Klon-s.d.Klon,inf),norm(d.Klat-s.d.Klat,inf));
assert(max([e.trim_state_max_difference,e.trim_input_max_difference,e.A_max_difference,e.B_max_difference])<1e-8,'F16:Delivery','Saved design does not match current source');
assert(e.gain_max_difference<1e-7,'F16:Delivery','Saved gains do not match current source');
e.trim_max_residual=norm(trim.residual,inf);e.jacobian=jac;
e.core_parity=verify_models(s.d,c);
names={'step_linear','step','circle','rectangle','step_noise','step_filtered','step_uncertain','step_large','inner_step_linear','inner_step'};
e.saved_metric_max_difference=0;
for k=1:numel(names)
 b=load(fullfile(root,'results',[names{k} '.mat']));m=f16_metrics(b.r,s.d);
 fields=fieldnames(m);
 for j=1:numel(fields)
  key=fields{j};v=m.(key);old=b.m.(key);
  if isnumeric(v)
   assert(isequal(size(v),size(old)) && isequal(isfinite(v),isfinite(old)),'F16:Delivery','Saved metric shape/validity differs');
   delta=abs(v(isfinite(v))-old(isfinite(v)));
   if ~isempty(delta),e.saved_metric_max_difference=max(e.saved_metric_max_difference,max(delta));end
  end
 end
end
assert(e.saved_metric_max_difference<1e-8,'F16:Delivery','Saved metrics do not agree with raw trajectories');
% A new complete nominal nonlinear step exercises the delivered controller.
old=pwd;restore=onCleanup(@()cd(old));cd(fullfile(folder,'legacy'));
cc=s.c;cc.backend='mex';cc.name='step';r=f16_simulate(s.d,cc,120,false);
b=load(fullfile(root,'results/step.mat'));
e.fresh_step_max_state_difference=max(abs(r.x-b.r.x),[],'all');
e.fresh_step_max_actuator_difference=max(abs(r.u-b.r.u),[],'all');
assert(e.fresh_step_max_state_difference<1e-6 && e.fresh_step_max_actuator_difference<1e-6,'F16:Delivery','Fresh nominal step differs from delivered run');
e.saved_raw_trajectories_checked=numel(names);
e.fresh_simulation='120 s nonlinear altitude/course step';
e.full_simulink_runs='Saved full-duration evidence; use run_simulink_checks(false) to rerun';
e.environment=version;e.status='PASS';
file=fopen(fullfile(root,'results/delivery_verification.json'),'w');
assert(file~=-1,'F16:File','Cannot write verification receipt');
fprintf(file,'%s',jsonencode(e,'PrettyPrint',true));fclose(file);
fprintf('Delivery verification PASS: fresh design, 100-state parity, 120 s nonlinear step, and %d saved raw trajectories.\n',numel(names));
end
