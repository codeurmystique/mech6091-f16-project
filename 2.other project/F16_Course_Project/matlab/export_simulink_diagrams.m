function export_simulink_diagrams()
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);s=load(fullfile(root,'results/design.mat'));assignin('base','d',s.d);assignin('base','c',s.c);
load_system(fullfile(folder,'F16_Nonlinear_Autopilot.slx'));
print('-sF16_Nonlinear_Autopilot','-dpng',fullfile(root,'figures','simulink_topology.png'));
print('-sF16_Nonlinear_Autopilot/NonlinearAircraft','-dpng',fullfile(root,'figures','simulink_force_superblock.png'));
close_system('F16_Nonlinear_Autopilot',0);
fprintf('Actual Simulink model diagrams exported.\n');
end
