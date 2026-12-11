function initialize_simulink()
% Model init preserves caller-selected experiment and loads only missing data.
folder=fileparts(mfilename('fullpath'));addpath(folder);addpath(fullfile(folder,'legacy'));
if ~evalin('base','exist(''d'',''var'')'),s=load(fullfile(fileparts(folder),'results/design.mat'));assignin('base','d',s.d);end
if ~evalin('base','exist(''c'',''var'')'),c=f16_config();assignin('base','c',c);end
c=evalin('base','c');
if c.noise
 rng(c.seed,'twister');c.noiseData=randn(12,50001)'.*c.noiseStd';assignin('base','c',c);
end
end
