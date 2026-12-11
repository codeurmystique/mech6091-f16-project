function f16_plot_results()
% Publication figures derive only from executed MATLAB/Simulink result files.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);out=fullfile(root,'figures');
set(groot,'defaultAxesFontSize',11,'defaultAxesFontName','Arial','defaultTextFontName','Arial','defaultLineLineWidth',1.6);
blue=[.02 .28 .47];orange=[.82 .34 .06];green=[.10 .45 .38];
s=load(fullfile(root,'results/step.mat'));n=s.r;s=load(fullfile(root,'results/step_linear.mat'));l=s.r;
f=figure('Visible','off','Color','w','Position',[50 50 1100 780]);tl=tiledlayout(3,1,'TileSpacing','compact');
nexttile;plot(l.t,l.x(:,3)*.3048,'Color',blue);hold on;plot(n.t,n.x(:,3)*.3048,'--','Color',orange);plot(n.t,n.ref(:,1)*.3048,':k');ylabel('Altitude (m)');legend('Linear plant','Nonlinear plant','Command','Location','southeast');grid on;
nexttile;plot(l.t,l.x(:,7)*.3048,'Color',blue);hold on;plot(n.t,n.x(:,7)*.3048,'--','Color',orange);yline(n.config.V0*.3048,':k');ylabel('Speed (m/s)');grid on;
nexttile;chi=arrayfun(@(k)rad2deg(f16_course(n.x(k,:)')),1:numel(n.t));plot(n.t,chi,'Color',orange);hold on;plot(n.t,rad2deg(n.ref(:,4)),':k');ylabel('Course (deg)');xlabel('Time (s)');grid on;
title(tl,'Fixed LQI autopilot: linear and nonlinear step response');savefigs(f,'step_comparison');
f=figure('Visible','off','Color','w','Position',[50 50 1100 720]);tl=tiledlayout(2,2,'TileSpacing','compact');
labels={'Thrust (lbf)','Elevator (deg)','Aileron (deg)','Rudder (deg)'};
for j=1:4,nexttile;plot(n.t,n.u(:,j),'Color',blue);hold on;plot(n.t,n.cmd(:,j),'--','Color',orange);ylabel(labels{j});xlabel('Time (s)');grid on;end
title(tl,'Actual actuator motion and commands');savefigs(f,'actuators');
for name={'circle','rectangle'}
 s=load(fullfile(root,'results',[name{1} '.mat']));r=s.r;c=r.config;
 if strcmp(name{1},'circle')
  a=linspace(0,2*pi,600);pn=c.circleRadius*sin(a);pe=c.circleRadius*(1-cos(a));
 else
  perimeter=4*(c.rectSide-2*c.circleRadius+pi*c.circleRadius/2);ss=linspace(0,perimeter,800);p=zeros(2,numel(ss));
  for k=1:numel(ss),p(:,k)=f16_rect_path(ss(k),c);end;pn=p(1,:);pe=p(2,:);
 end
 f=figure('Visible','off','Color','w','Position',[50 50 1100 750]);tl=tiledlayout(2,2,'TileSpacing','compact');
 nexttile;plot(pe*.3048/1000,pn*.3048/1000,':k');hold on;plot(r.x(:,2)*.3048/1000,r.x(:,1)*.3048/1000,'Color',blue);axis equal;grid on;xlabel('East (km)');ylabel('North (km)');legend('Reference path','F-16','Location','best');
 nexttile;plot(r.t,r.ref(:,5)*.3048,'Color',orange);ylabel('Path error (m)');xlabel('Time (s)');grid on;
 nexttile;plot(r.t,r.x(:,3)*.3048,'Color',blue);ylabel('Altitude (m)');xlabel('Time (s)');grid on;
 nexttile;plot(r.t,rad2deg(r.x(:,4)),'Color',green);hold on;plot(r.t,rad2deg(r.ref(:,3)),':k');ylabel('Bank (deg)');xlabel('Time (s)');grid on;
 title(tl,sprintf('%s path at %.0f m/s',[upper(name{1}(1)) name{1}(2:end)],c.V0*.3048));savefigs(f,[name{1} '_tracking']);
end
f=figure('Visible','off','Color','w','Position',[50 50 1100 720]);tl=tiledlayout(2,1,'TileSpacing','compact');
names={'step','step_noise','step_filtered'};col={blue,orange,green};
for j=1:3,s=load(fullfile(root,'results',[names{j} '.mat']));r=s.r;nexttile(1);hold on;plot(r.t,(r.x(:,3)-r.ref(:,1))*.3048,'Color',col{j});nexttile(2);hold on;plot(r.t,r.cmd(:,2),'Color',col{j});end
nexttile(1);ylabel('Altitude error (m)');grid on;legend('No noise','Raw noisy states','Filtered noisy states');
nexttile(2);ylabel('Elevator command (deg)');xlabel('Time (s)');grid on;xlim([50 60]);title(tl,'Measurement noise and an 80 ms low-pass filter');savefigs(f,'noise_comparison');
f=figure('Visible','off','Color','w','Position',[50 50 1100 720]);tl=tiledlayout(2,1,'TileSpacing','compact');
for j=1:2,nm='step';if j==2,nm='step_uncertain';end;s=load(fullfile(root,'results',[nm '.mat']));r=s.r;nexttile(1);hold on;plot(r.t,(r.x(:,3)-r.ref(:,1))*.3048,'Color',col{j});nexttile(2);hold on;plot(r.t,(r.x(:,7)-r.ref(:,2))*.3048,'Color',col{j});end
nexttile(1);ylabel('Altitude error (m)');grid on;legend('Nominal','Mass +10%, aero -10%');nexttile(2);ylabel('Speed error (m/s)');xlabel('Time (s)');grid on;title(tl,'Fixed gains with simultaneous model uncertainty');savefigs(f,'uncertainty');
s=load(fullfile(root,'results/design.mat'));d=s.d;
f=figure('Visible','off','Color','w','Position',[50 50 1100 520]);tl=tiledlayout(1,2,'TileSpacing','compact');
for j=1:2,nexttile;if j==1,op=eig(d.Alon);cp=d.lonPoles;ttl='Longitudinal';else,op=eig(d.Alat);cp=d.latPoles;ttl='Lateral';end
plot(real(op),imag(op),'x','Color',orange,'MarkerSize',10);hold on;plot(real(cp),imag(cp),'o','Color',blue,'MarkerSize',7);xline(0,':k');ylabel('Imaginary (rad/s)');xlabel('Real (1/s)');grid on;title(ttl);legend('Aircraft open loop','LQI with actuators');end
title(tl,'Continuous design poles');savefigs(f,'poles');
fprintf('Seven evidence figures exported as PNG and vector PDF.\n');
 function savefigs(fig,name)
  exportgraphics(fig,fullfile(out,[name '.png']),'Resolution',180);exportgraphics(fig,fullfile(out,[name '.pdf']),'ContentType','vector');close(fig);
 end
end
