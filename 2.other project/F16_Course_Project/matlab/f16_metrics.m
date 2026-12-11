function m=f16_metrics(r,d)
t=r.t;x=r.x;ref=r.ref;c=r.config;
m.name=r.name;m.linear=r.linear;m.duration=t(end);
m.altitude_rmse_m=sqrt(mean((x(:,3)-ref(:,1)).^2))*.3048;
m.speed_rmse_ms=sqrt(mean((x(:,7)-ref(:,2)).^2))*.3048;
m.max_speed_error_ms=max(abs(x(:,7)-ref(:,2)))*.3048;
m.max_bank_deg=max(abs(rad2deg(x(:,4))));m.max_alpha_deg=max(rad2deg(x(:,8)));m.max_beta_deg=max(abs(rad2deg(x(:,9))));
m.final_altitude_error_m=(x(end,3)-ref(end,1))*.3048;
m.final_speed_error_ms=(x(end,7)-ref(end,2))*.3048;
m.max_surface_deg=max(abs(r.u(:,2:4)),[],1);
m.max_surface_rate_degs=max(abs(diff(r.u(:,2:4))/c.Ts),[],1);
m.max_thrust_lbf=max(r.u(:,1));m.min_thrust_lbf=min(r.u(:,1));
m.command_saturation_fraction=mean(any(r.cmd<=c.lower'+1e-8|r.cmd>=c.upper'-1e-8,2));
m.path_rmse_m=sqrt(mean(ref(t>=30,5).^2))*.3048;
m.path_max_m=max(abs(ref(t>=30,5)))*.3048;
if startsWith(r.name,'step')
 idx=t>=5;err=(x(:,3)-(c.h0+c.altStep)); band=.02*c.altStep;
 violation=find(idx & abs(err)>band,1,'last');
 if isempty(violation),m.altitude_settling_s=0;elseif violation<numel(t),m.altitude_settling_s=t(violation+1)-5;else,m.altitude_settling_s=NaN;end
 m.altitude_overshoot_percent=max(0,max(err(idx))/c.altStep*100);
 id=t>=30;course=arrayfun(@(k)f16_course(x(k,:)'),find(id));he=atan2(sin(course-ref(id,4)),cos(course-ref(id,4)));
 m.final_heading_error_deg=rad2deg(he(end));
 m.heading_rmse_deg=rad2deg(sqrt(mean(he.^2)));
else,m.altitude_settling_s=NaN;m.altitude_overshoot_percent=NaN;m.final_heading_error_deg=NaN;m.heading_rmse_deg=NaN;end
assert(all(isfinite(x),'all'),'F16:Simulation','Non-finite result');
assert(all(r.u>=c.lower'-1e-6 & r.u<=c.upper'+1e-6,'all'),'F16:Actuator','Actuator bounds failed');
end
