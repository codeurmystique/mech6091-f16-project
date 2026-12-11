function run_experiments()
% Reproduce all numerical evidence from original course tables and fixed seeds.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);addpath(folder);addpath(fullfile(folder,'legacy'));
s=load(fullfile(root,'results/design.mat'));c=s.c;d=s.d;
e=verify_models(d,c);save(fullfile(root,'results/model_verification.mat'),'e');
f=fopen(fullfile(root,'results/model_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
old=pwd;restore=onCleanup(@()cd(old));cd(fullfile(folder,'legacy'));
c.backend='mex';
cases={'step_linear','step','circle','rectangle','step_noise','step_filtered','step_uncertain','step_large'};
metrics=cell(size(cases));
for j=1:numel(cases)
 cc=c;islin=false;T=120;
 switch cases{j}
  case 'step_linear',cc.name='step';islin=true;
  case 'circle',cc.name='circle';T=360;
  case 'rectangle',cc.name='rectangle';T=580;
  case 'step_noise',cc.name='step_noise';cc.noise=true;
  case 'step_filtered',cc.name='step_filtered';cc.noise=true;cc.filter=true;
  case 'step_uncertain',cc.name='step_uncertain';cc.backend='matlab';cc.massScale=1.10;cc.aeroScale=.90;
  case 'step_large',cc.name='step_large';cc.altStep=1000/.3048;cc.headingStep=deg2rad(30);T=180;
  otherwise,cc.name='step';
 end
 fprintf('Running %s (%g s)...\n',cases{j},T);tic;r=f16_simulate(d,cc,T,islin);m=f16_metrics(r,d);fprintf('Done %.2f s, h RMSE %.3f m, speed RMSE %.3f m/s, path RMSE %.3f m\n',toc,m.altitude_rmse_m,m.speed_rmse_ms,m.path_rmse_m);
 export_result(r,m,root);metrics{j}=m;
end
f=fopen(fullfile(root,'results/all_metrics.json'),'w');fprintf(f,'%s',jsonencode(metrics,'PrettyPrint',true));fclose(f);
% Time-step refinement: same 50 Hz controller, two RK4 substeps per tick.
cc=c;cc.name='step';cc.substeps=2;r2=f16_simulate(d,cc,120,false);baseline=load(fullfile(root,'results/step.mat'));
e.refinement_max_altitude_m=max(abs(r2.x(:,3)-baseline.r.x(:,3)))*.3048;
e.refinement_max_speed_ms=max(abs(r2.x(:,7)-baseline.r.x(:,7)))*.3048;
e.refinement_max_bank_deg=max(abs(rad2deg(r2.x(:,4)-baseline.r.x(:,4))));
f=fopen(fullfile(root,'results/model_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
save(fullfile(root,'results/model_verification.mat'),'e');
% Exports for source-grounded reports without a Python scientific stack.
payload=struct('x0',d.x0,'u0',d.u0,'Alon',d.Alon,'Blon',d.Blon,'Alat',d.Alat,'Blat',d.Blat,'Klon',d.Klon,'Klat',d.Klat,'Qlon',d.Qlon,'Rlon',d.Rlon,'Qlat',d.Qlat,'Rlat',d.Rlat,'lonPoles',[real(d.lonPoles) imag(d.lonPoles)],'latPoles',[real(d.latPoles) imag(d.latPoles)],'openLonPoles',[real(eig(d.Alon)) imag(eig(d.Alon))],'openLatPoles',[real(eig(d.Alat)) imag(eig(d.Alat))],'lonRank',d.lonRank,'latRank',d.latRank,'jacobian',d.jacobian,'atmos',f16_atmos(d.x0(3),d.x0(7)),'lef',f16_lef(d.x0));
payload.lonControllability=d.lonControllability;payload.latControllability=d.latControllability;
payload.Afull=d.A;payload.Bfull=d.B;
writematrix(d.A,fullfile(root,'results','A_full.csv'));writematrix(d.B,fullfile(root,'results','B_full.csv'));
f=fopen(fullfile(root,'results/design.json'),'w');fprintf(f,'%s',jsonencode(payload,'PrettyPrint',true));fclose(f);
fprintf('All eight experiments and refinement check finished.\n');
end
