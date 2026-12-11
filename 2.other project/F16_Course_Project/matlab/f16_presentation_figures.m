function f16_presentation_figures()
% Focused plots with large labels for projection, using full recorded data.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);out=fullfile(root,'figures');
set(groot,'defaultAxesFontSize',22,'defaultAxesFontName','Arial','defaultTextFontName','Arial','defaultLegendFontSize',18,'defaultLineLineWidth',2);
blue=[.02 .28 .47];orange=[.82 .34 .06];green=[.10 .45 .38];
a=load(fullfile(root,'results/step_linear.mat'));b=load(fullfile(root,'results/step.mat'));l=a.r;n=b.r;
f=figure('Visible','off','Color','w','Position',[20 20 1100 620]);
plot(l.t,l.x(:,3)*.3048,'Color',blue);hold on;plot(n.t,n.x(:,3)*.3048,'--','Color',orange);plot(n.t,n.ref(:,1)*.3048,':k');
xlabel('Time (s)');ylabel('Altitude (m)');grid on;legend('Linear plant','Nonlinear plant','Command','Location','southeast');savepng(f,'deck_step');
for name={'circle','rectangle'}
 s=load(fullfile(root,'results',[name{1} '.mat']));r=s.r;c=r.config;
 if strcmp(name{1},'circle'),q=linspace(0,2*pi,700);pn=c.circleRadius*sin(q);pe=c.circleRadius*(1-cos(q));
 else,P=4*(c.rectSide-2*c.circleRadius+pi*c.circleRadius/2);ss=linspace(0,P,700);p=zeros(2,numel(ss));for k=1:numel(ss),p(:,k)=f16_rect_path(ss(k),c);end;pn=p(1,:);pe=p(2,:);end
 f=figure('Visible','off','Color','w','Position',[20 20 1200 640]);tiledlayout(1,2,'TileSpacing','compact');
 nexttile;plot(pe*.3048/1000,pn*.3048/1000,':k');hold on;plot(r.x(:,2)*.3048/1000,r.x(:,1)*.3048/1000,'Color',blue);axis equal;grid on;xlabel('East (km)');ylabel('North (km)');
 nexttile;plot(r.t,r.ref(:,5)*.3048,'Color',orange);grid on;xlabel('Time (s)');ylabel('Path error (m)');savepng(f,['deck_' name{1}]);
end
f=figure('Visible','off','Color','w','Position',[20 20 1100 620]);names={'step','step_noise','step_filtered'};colors={blue,orange,green};
for j=1:3,s=load(fullfile(root,'results',[names{j} '.mat']));r=s.r;plot(r.t,r.cmd(:,2),'Color',colors{j});hold on;end
xlim([50 55]);xlabel('Time (s)');ylabel('Elevator command (deg)');grid on;legend('No noise','Raw noise','Filtered noise','Location','southwest');savepng(f,'deck_noise');
s=load(fullfile(root,'results/design.mat'));d=s.d;f=figure('Visible','off','Color','w','Position',[20 20 1200 600]);tiledlayout(1,2,'TileSpacing','compact');
for j=1:2,nexttile;if j==1,op=eig(d.Alon);cp=d.lonPoles;titleText='Longitudinal';else,op=eig(d.Alat);cp=d.latPoles;titleText='Lateral';end
plot(real(op),imag(op),'x','Color',orange,'MarkerSize',12);hold on;plot(real(cp),imag(cp),'o','Color',blue,'MarkerSize',8);xline(0,':k');grid on;title(titleText);xlabel('Real (1/s)');ylabel('Imaginary (rad/s)');end
savepng(f,'deck_poles');
f=figure('Visible','off','Color','w','Position',[20 20 1200 640]);tiledlayout(1,2,'TileSpacing','compact');
for j=1:2,name='step';if j==2,name='step_uncertain';end;s=load(fullfile(root,'results',[name '.mat']));r=s.r;nexttile(1);hold on;plot(r.t,(r.x(:,3)-r.ref(:,1))*.3048,'Color',colors{j});nexttile(2);hold on;plot(r.t,(r.x(:,7)-r.ref(:,2))*.3048,'Color',colors{j});end
nexttile(1);ylabel('Altitude error (m)');xlabel('Time (s)');grid on;legend('Nominal','Uncertain','Location','southeast');nexttile(2);ylabel('Speed error (m/s)');xlabel('Time (s)');grid on;savepng(f,'deck_uncertainty');
fprintf('Six projection-friendly evidence figures exported.\n');
 function savepng(fig,name),exportgraphics(fig,fullfile(out,[name '.png']),'Resolution',180);close(fig);end
end
