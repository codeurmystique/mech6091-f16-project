function run_project(stage)
% Public entry point: run_project('all'|'numerical'|'simulink'|'media'|'verify').
if nargin==0,stage='all';end
folder=fileparts(mfilename('fullpath'));addpath(folder);addpath(fullfile(folder,'legacy'));
root=fileparts(folder);if ~isfolder(fullfile(root,'results')),mkdir(fullfile(root,'results'));end
switch stage
 case 'all',setup_project;run_experiments;f16_validate;verify_boundaries;verify_controllability;run_simulink_checks;run_pure_lqi_tests;export_simulink_diagrams;f16_plot_results;f16_presentation_figures;f16_demo;verify_media;
 case 'numerical',setup_project;run_experiments;f16_validate;verify_boundaries;verify_controllability;run_pure_lqi_tests(false);
 case 'simulink',run_simulink_checks;run_pure_lqi_tests;export_simulink_diagrams;
 case 'media',f16_plot_results;f16_presentation_figures;f16_demo;verify_media;
 case 'verify',verify_delivery;f16_validate;verify_boundaries;
 otherwise,error('F16:Stage','Unknown stage %s',stage);
end
end
