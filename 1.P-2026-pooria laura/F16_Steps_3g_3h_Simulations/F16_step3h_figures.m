function F16_step3h_figures(runDir)
% Generate the two report figures from the saved nonlinear histories.
s=load(fullfile(runDir,'step3h_histories.mat'));
t=s.t; d=s.logData; m=s.metrics;
fig=figure('Visible','off','Renderer','painters','Color','w','Position',[50 50 900 570]);
done=onCleanup(@()close(fig)); %#ok<NASGU>
colors=[0.20 0.30 0.40;0.78 0.30 0.08;0.00 0.40 0.55];
ids=[find([d.amp]==5 & [d.seed]==0 & [d.filter]==0), ...
     find([d.seed]==101 & [d.filter]==0),find([d.seed]==101 & [d.filter]==1)];
subplot(2,1,1); hold on;
for k=1:3
    j=ids(k); keep=t>=10 & t<=15;
    plot(t(keep),d(j).phi(keep)-5,'Color',colors(k,:),'LineWidth',1.1);
end
ylabel('True bank minus 5 deg (deg)'); xlabel('Time (s)'); grid on;
title('Bank tracking after settling (noise seed 101)');
legend('Ideal measurement','Noisy measurement','Filtered measurement','Location','best');
subplot(2,1,2); hold on
for k=1:3
    j=ids(k); keep=t>=12 & t<=12.6;
    plot(t(keep),d(j).cmd(keep,1),'Color',colors(k,:),'LineWidth',1.2);
end
ylabel('Aileron command (deg from trim)'); xlabel('Time (s)'); grid on;
title('Aileron command over a 0.6 s interval');
print(fig,fullfile(runDir,'measurement_noise.png'),'-dpng','-r180');
clf(fig); clean=find([d.seed]==0 & [d.filter]==0);
subplot(2,1,1); hold on;
for j=clean
    plot(t,d(j).V-600,'LineWidth',1.5);
end
ylabel('Airspeed departure (ft/s)'); xlabel('Time (s)'); grid on;
legend(compose('%g deg',[d(clean).amp]),'Location','best');
title('Nonlinear airspeed with thrust and elevator held at trim');
subplot(2,1,2); cleanRows=m.Seed==0 & m.Filter==0;
[angles,order]=sort(m.Step_deg(cleanRows)); err=m.LinearGap_deg(cleanRows);
plot(angles,err(order),'o-','Color',colors(3,:),'LineWidth',1.6,'MarkerFaceColor',colors(3,:));
xticks(angles); xlim([1 11]); xlabel('Command amplitude (deg)'); ylabel('Peak bank difference (deg)'); grid on;
title('Nonlinear versus scaled linear bank response after command onset');
print(fig,fullfile(runDir,'nonlinear_command_sweep.png'),'-dpng','-r180');
end
