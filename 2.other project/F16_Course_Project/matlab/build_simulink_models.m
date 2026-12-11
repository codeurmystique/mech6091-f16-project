function build_simulink_models(d,c)
% Creates genuine editable .slx models, including explicit force/moment blocks.
folder=fileparts(mfilename('fullpath'));assignin('base','d',d);assignin('base','c',c);
% Explicit library startup avoids a native startup race seen on this host.
load_system('simulink');fprintf('Simulink library initialized.\n');
models={'F16_Nonlinear_Autopilot','F16_Linear_Autopilot','F16_Russell_Comparison'};
for index=1:3
 name=models{index};fprintf('Building %s...\n',name);if bdIsLoaded(name),close_system(name,0);end
 new_system(name);set_param(name,'SolverType','Fixed-step','Solver','ode4','FixedStep',num2str(c.Ts/2),'StopTime','120','ReturnWorkspaceOutputs','on');
 add_block('simulink/Continuous/Integrator',[name '/AircraftState'],'InitialCondition','d.x0','Position',[650 190 695 235]);
 add_block('simulink/Continuous/Integrator',[name '/ActualActuators'],'InitialCondition','d.u0','Position',[355 85 400 125]);
 add_block('simulink/Signal Routing/Mux',[name '/StateAndActuators'],'Inputs','2','Position',[770 160 775 260]);
 add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[name '/Autopilot_50Hz'],'FunctionName','sf_f16_autopilot','Parameters','d,c','Position',[70 180 220 245]);
 add_block('simulink/Signal Routing/Mux',[name '/ActuatorInputs'],'Inputs','2','Position',[260 75 265 135]);
 add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[name '/ActuatorLagAndLimits'],'FunctionName','sf_f16_term','Parameters','''actuator'',c','Position',[290 85 330 125]);
 add_line(name,'ActualActuators/1','ActuatorInputs/1','autorouting','on');add_line(name,'Autopilot_50Hz/1','ActuatorInputs/2','autorouting','on');
 add_line(name,'ActuatorInputs/1','ActuatorLagAndLimits/1');add_line(name,'ActuatorLagAndLimits/1','ActualActuators/1');
 add_line(name,'ActualActuators/1','StateAndActuators/2','autorouting','on');
 add_line(name,'StateAndActuators/1','Autopilot_50Hz/1','autorouting','on');
 if index==1
  add_block('simulink/Ports & Subsystems/Subsystem',[name '/NonlinearAircraft'],'Position',[460 185 610 245]);
  ss=[name '/NonlinearAircraft'];Simulink.SubSystem.deleteContents(ss);
  add_block('simulink/Ports & Subsystems/In1',[ss '/State'],'Port','1','Position',[20 100 45 120]);
  add_block('simulink/Ports & Subsystems/In1',[ss '/Controls'],'Port','2','Position',[20 265 45 285]);
  add_block('simulink/Signal Routing/Mux',[ss '/AeroInputs'],'Inputs','2','Position',[70 90 75 170]);
  add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[ss '/AerodynamicTables'],'FunctionName','sf_f16_term','Parameters','''aero'',c','Position',[100 85 220 125]);
  add_block('simulink/Signal Routing/Demux',[ss '/SixLoads'],'Outputs','6','Position',[250 40 255 200]);
  terms={'AxialForce_X','SideForce_Y','NormalForce_Z','RollingMoment_L','PitchingMoment_M','YawingMoment_N'};
  for k=1:6
   add_block('simulink/Math Operations/Gain',[ss '/' terms{k}],'Gain','1','Position',[285 20+32*k 395 42+32*k]);
   add_line(ss,['SixLoads/' num2str(k)],[terms{k} '/1']);
  end
  add_block('simulink/Signal Routing/Mux',[ss '/AeroForces'],'Inputs','3','Position',[425 45 430 130]);
  add_block('simulink/Signal Routing/Mux',[ss '/AeroMoments'],'Inputs','3','Position',[425 145 430 230]);
  for k=1:3,add_line(ss,[terms{k} '/1'],['AeroForces/' num2str(k)]);add_line(ss,[terms{k+3} '/1'],['AeroMoments/' num2str(k)]);end
  add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[ss '/GravityForce'],'FunctionName','sf_f16_term','Parameters','''gravity'',c','Position',[120 205 225 235]);
  add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[ss '/ThrustForce'],'FunctionName','sf_f16_term','Parameters','''thrust'',c','Position',[120 265 225 295]);
  add_block('simulink/Math Operations/Sum',[ss '/TotalBodyForce'],'Inputs','+++','Position',[480 70 505 110]);
  add_block('simulink/Signal Routing/Mux',[ss '/RigidBodyInputs'],'Inputs','3','Position',[550 65 555 195]);
  add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[ss '/NewtonEuler_6DOF'],'FunctionName','sf_f16_term','Parameters','''rigidbody'',c','Position',[585 100 705 155]);
  add_block('simulink/Ports & Subsystems/Out1',[ss '/StateDerivative'],'Position',[745 115 770 135]);
  add_line(ss,'State/1','AeroInputs/1');add_line(ss,'Controls/1','AeroInputs/2','autorouting','on');add_line(ss,'AeroInputs/1','AerodynamicTables/1');add_line(ss,'AerodynamicTables/1','SixLoads/1');
  add_line(ss,'State/1','GravityForce/1','autorouting','on');add_line(ss,'Controls/1','ThrustForce/1');
  add_line(ss,'AeroForces/1','TotalBodyForce/1');add_line(ss,'GravityForce/1','TotalBodyForce/2','autorouting','on');add_line(ss,'ThrustForce/1','TotalBodyForce/3','autorouting','on');
  add_line(ss,'State/1','RigidBodyInputs/1','autorouting','on');add_line(ss,'TotalBodyForce/1','RigidBodyInputs/2');add_line(ss,'AeroMoments/1','RigidBodyInputs/3','autorouting','on');
  add_line(ss,'RigidBodyInputs/1','NewtonEuler_6DOF/1');add_line(ss,'NewtonEuler_6DOF/1','StateDerivative/1');
  add_line(name,'AircraftState/1','NonlinearAircraft/1','autorouting','on');add_line(name,'ActualActuators/1','NonlinearAircraft/2','autorouting','on');add_line(name,'NonlinearAircraft/1','AircraftState/1');
 elseif index==2
  % Native linear block: deviations plus explicit moving-trim navigation.
  delete_block([name '/AircraftState']);
  add_block('simulink/Math Operations/Bias',[name '/ActuatorDeviation'],'Bias','-d.u0','Position',[440 175 495 205]);
  add_block('simulink/Continuous/State-Space',[name '/LinearAircraft'],'A','d.A','B','d.B','C','eye(12)','D','zeros(12,4)','X0','zeros(12,1)','Position',[530 175 610 215]);
  add_block('simulink/Sources/Clock',[name '/Clock'],'Position',[440 285 465 305]);
  add_block('simulink/Math Operations/Gain',[name '/MovingEquilibrium'],'Gain','f16_rhs(d.x0,d.u0,c)','Multiplication','Matrix(K*u)','Position',[490 285 600 315]);
  add_block('simulink/Math Operations/Bias',[name '/TrimState'],'Bias','d.x0','Position',[620 285 690 315]);
  add_block('simulink/Math Operations/Sum',[name '/AircraftState'],'Inputs','++','Position',[650 190 680 230]);
  add_line(name,'ActualActuators/1','ActuatorDeviation/1','autorouting','on');add_line(name,'ActuatorDeviation/1','LinearAircraft/1');add_line(name,'LinearAircraft/1','AircraftState/1');
  add_line(name,'Clock/1','MovingEquilibrium/1');add_line(name,'MovingEquilibrium/1','TrimState/1');add_line(name,'TrimState/1','AircraftState/2','autorouting','on');
 else
  add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[name '/OriginalPlantWithCzqCorrection'],'FunctionName','sf_f16_term','Parameters','''mex'',c','Position',[480 185 615 245]);
  add_line(name,'StateAndActuators/1','OriginalPlantWithCzqCorrection/1','autorouting','on');add_line(name,'OriginalPlantWithCzqCorrection/1','AircraftState/1');
 end
 add_line(name,'AircraftState/1','StateAndActuators/1','autorouting','on');
 logs={'States','Actuators','Commands','References'};src={'AircraftState/1','ActualActuators/1','Autopilot_50Hz/1','Autopilot_50Hz/2'};
 for j=1:4
  add_block('simulink/Sinks/To Workspace',[name '/' logs{j}],'VariableName',['sim_' lower(logs{j})],'SaveFormat','Structure With Time','Position',[900 45+60*j 1035 75+60*j]);
  add_line(name,src{j},[logs{j} '/1'],'autorouting','on');
 end
 set_param(name,'InitFcn','initialize_simulink');
 save_system(name,fullfile(folder,[name '.slx']));close_system(name,0);
end
fprintf('Three editable Simulink models created.\n');
end
