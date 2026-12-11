folder=fileparts(mfilename('fullpath'));addpath(folder);
[c,d]=setup_project();disp(d.Alon);disp(d.Blon);disp(d.Klon);disp(d.Klat);
c.name='step';r=f16_simulate(d,c,120,false);m=f16_metrics(r,d);disp(m);
save(fullfile(fileparts(folder),'results/probe.mat'),'r','m');
