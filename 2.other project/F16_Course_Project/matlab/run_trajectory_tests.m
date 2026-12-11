function run_trajectory_tests()
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);addpath(folder);addpath(fullfile(folder,'legacy'));
s=load(fullfile(root,'results/design.mat'));d=s.d;c=f16_config();save(fullfile(root,'results/design.mat'),'c','d');
old=pwd;restore=onCleanup(@()cd(old));cd(fullfile(folder,'legacy'));c.backend='mex';
for name={'circle','rectangle'}
 cc=c;cc.name=name{1};T=360;if strcmp(cc.name,'rectangle'),T=580;end
 tic;r=f16_simulate(d,cc,T,false);m=f16_metrics(r,d);export_result(r,m,root);disp(m);fprintf('Run took %.2f s\n',toc);
end
end
