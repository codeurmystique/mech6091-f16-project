function checks=f16_validate()
% Acceptance checks exercise engineering requirements and independent invariants.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);s=load(fullfile(root,'results/design.mat'));d=s.d;c=s.c;
checks=struct;
assert(all(eig(c.J)>0),'F16:Inertia','Inertia must be positive definite');
w=[.2;-.3;.4];xTest=d.x0;xTest(10:12)=w;
dxTest=f16_rigidbody(xTest,zeros(3,1),zeros(3,1),c);
checks.energy_power_residual=abs(w'*c.J*dxTest(10:12));
assert(checks.energy_power_residual<1e-10,'F16:Energy','Torque-free rotation should conserve kinetic energy');
P=4*(c.rectSide-2*c.circleRadius+pi*c.circleRadius/2);a=f16_rect_path(0,c);b=f16_rect_path(P,c);
assert(norm(a-b)<1e-8,'F16:Path','Rounded rectangle must close');
checks.rectangle_join_max_ft=0;
for k=0:3
 for q=[k*(P/4),k*(P/4)+c.rectSide-2*c.circleRadius]
  p1=f16_rect_path(q-1e-5,c);p2=f16_rect_path(q+1e-5,c);
  checks.rectangle_join_max_ft=max(checks.rectangle_join_max_ft,norm(p1-p2));
 end
end
assert(checks.rectangle_join_max_ft<3e-5,'F16:Path','Path has a position discontinuity');
checks.circle_required_bank_deg=rad2deg(atan(c.V0^2/(c.g*c.circleRadius)));
assert(checks.circle_required_bank_deg<rad2deg(c.bankLimit),'F16:Path','Circle demands infeasible bank');
% Exact sampled linear plant with held commands and Euler controller integrals.
Ap=[d.A d.B;zeros(4,12) -diag(1./c.tau)];Bp=[zeros(12,4);diag(1./c.tau)];
E=expm([Ap Bp;zeros(4,20)]*c.Ts);Phi=E(1:16,1:16);Gamma=E(1:16,17:20);
G=zeros(4,19);G(1:2,d.lon)=-d.Kxlon(:,1:5);G(1:2,13:14)=-d.Kxlon(:,6:7);G(1:2,17:18)=-d.Kilon;
G(3:4,d.lat)=-d.Kxlat(:,1:4);G(3:4,15:16)=-d.Kxlat(:,5:6);G(3:4,19)=-d.Kilat;
H=zeros(3,19);H(1,3)=-1;H(2,7)=-1;H(3,4)=-1;
for j=1:12,e=zeros(12,1);e(j)=1e-5;dc=(f16_course(d.x0+e)-f16_course(d.x0-e))/(2e-5);H(3,j)=H(3,j)-c.V0/(c.g*c.guidanceTime)*dc;end
M=[Phi zeros(16,3)]+Gamma*G;M=[M;[zeros(3,16) eye(3)]+c.Ts*H];
idx=3:19;p=eig(M(idx,idx));checks.sampled_spectral_radius=max(abs(p));checks.sampled_poles=[real(p) imag(p)];
assert(checks.sampled_spectral_radius<1,'F16:Sampled','50 Hz sampled closed loop unstable');
allnames={'step_linear','step','circle','rectangle','step_noise','step_filtered','step_uncertain','step_large'};
metrics=cell(size(allnames));
for j=1:numel(allnames)
 s=load(fullfile(root,'results',[allnames{j} '.mat']));m=f16_metrics(s.r,d);metrics{j}=m;
 assert(all(m.max_surface_rate_degs<=c.rate(2:4)'+1e-3),'F16:Rate','Actuator rate limit exceeded');
 assert(m.max_beta_deg<5 && m.max_alpha_deg<15,'F16:Envelope','Test leaves assumed low-angle envelope');
end
nom=metrics{2};cir=metrics{3};rect=metrics{4};unc=metrics{7};large=metrics{8};
assert(nom.altitude_settling_s<60 && nom.altitude_overshoot_percent<10,'F16:Step','Nominal altitude performance failed');
assert(abs(nom.final_altitude_error_m)<1 && abs(nom.final_speed_error_ms)<.1 && abs(nom.final_heading_error_deg)<.2,'F16:Step','Nominal final error failed');
assert(cir.path_rmse_m<100 && rect.path_rmse_m<200,'F16:Trajectory','Path RMS tolerance failed');
assert(cir.max_bank_deg<35.1 && rect.max_bank_deg<35.1,'F16:Bank','Bank envelope exceeded');
assert(abs(unc.final_altitude_error_m)<5 && abs(unc.final_speed_error_ms)<1,'F16:Uncertainty','Uncertainty case does not recover');
assert(abs(large.final_altitude_error_m)<5 && abs(large.final_speed_error_ms)<1,'F16:Large','Large-command case does not recover');
a=load(fullfile(root,'results/step_noise.mat'));b=load(fullfile(root,'results/step_filtered.mat'));
ix=a.r.t>=60;checks.raw_elevator_command_jitter_deg=std(diff(a.r.cmd(ix,2)));checks.filtered_elevator_command_jitter_deg=std(diff(b.r.cmd(ix,2)));
assert(checks.filtered_elevator_command_jitter_deg<checks.raw_elevator_command_jitter_deg,'F16:Noise','Filter fails to reduce command jitter');
checks.metrics=metrics;checks.status='PASS';checks.environment=version;
f=fopen(fullfile(root,'results/acceptance_checks.json'),'w');fprintf(f,'%s',jsonencode(checks,'PrettyPrint',true));fclose(f);
fprintf('Engineering acceptance checks PASS; sampled radius %.8f, jitter %.4g to %.4g deg\n',checks.sampled_spectral_radius,checks.raw_elevator_command_jitter_deg,checks.filtered_elevator_command_jitter_deg);
end
