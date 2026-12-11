function beautify_models()
% Display-only spacing changes; equations, parameters and connectivity stay fixed.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);s=load(fullfile(root,'results/design.mat'));assignin('base','d',s.d);assignin('base','c',s.c);
name='F16_Nonlinear_Autopilot';load_system(fullfile(folder,[name '.slx']));ss=[name '/NonlinearAircraft'];
terms={'AxialForce_X','SideForce_Y','NormalForce_Z','RollingMoment_L','PitchingMoment_M','YawingMoment_N'};
for k=1:6,y=50+60*(k-1);set_param([ss '/' terms{k}],'Position',[300 y 450 y+30]);end
set_param([ss '/State'],'Position',[20 155 45 175]);set_param([ss '/Controls'],'Position',[20 500 45 520]);
set_param([ss '/AeroInputs'],'Position',[70 145 75 205]);set_param([ss '/AerodynamicTables'],'Position',[100 145 220 195]);
set_param([ss '/SixLoads'],'Position',[255 45 260 400]);
set_param([ss '/AeroForces'],'Position',[490 45 495 200]);set_param([ss '/AeroMoments'],'Position',[490 230 495 385]);
set_param([ss '/GravityForce'],'Position',[125 435 245 475]);set_param([ss '/ThrustForce'],'Position',[125 500 245 540]);
set_param([ss '/TotalBodyForce'],'Position',[550 135 585 185]);set_param([ss '/RigidBodyInputs'],'Position',[635 120 640 405]);
set_param([ss '/NewtonEuler_6DOF'],'Position',[680 230 825 280]);set_param([ss '/StateDerivative'],'Position',[875 245 900 265]);
% Native display layout preserves all connections and block parameters.
Simulink.BlockDiagram.arrangeSystem(ss);
save_system(name);close_system(name,0);
export_simulink_diagrams();fprintf('Nonlinear superblock display spacing improved.\n');
end
