function export_result(r,m,root)
% Raw data in MATLAB and CSV, metrics as JSON for report/presentation provenance.
name=r.name;if r.linear,name=[name '_linear'];end
save(fullfile(root,'results',[name '.mat']),'r','m');
names={'t_s','north_ft','east_ft','altitude_ft','phi_rad','theta_rad','psi_rad','V_fts','alpha_rad','beta_rad','p_rads','q_rads','r_rads','thrust_lbf','elevator_deg','aileron_deg','rudder_deg','thrust_cmd_lbf','elevator_cmd_deg','aileron_cmd_deg','rudder_cmd_deg','href_ft','Vref_fts','bankref_rad','courseref_rad','path_error_ft'};
writetable(array2table([r.t r.x r.u r.cmd r.ref],'VariableNames',names),fullfile(root,'results',[name '.csv']));
f=fopen(fullfile(root,'results',[name '_metrics.json']),'w');fprintf(f,'%s',jsonencode(m,'PrettyPrint',true));fclose(f);
end
