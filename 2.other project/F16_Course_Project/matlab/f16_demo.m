function f16_demo()
% Two MP4 demos of executed nonlinear trajectories, with a magnified aircraft symbol.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);
for name={'circle','rectangle'}
 s=load(fullfile(root,'results',[name{1} '.mat']));r=s.r;c=r.config;
 f=figure('Visible','off','Color','w','Position',[20 20 1280 720]);tl=tiledlayout(1,2,'TileSpacing','compact');
 ax=nexttile;hold(ax,'on');grid(ax,'on');axis(ax,'equal');
 if strcmp(name{1},'circle')
  q=linspace(0,2*pi,500);pn=c.circleRadius*sin(q);pe=c.circleRadius*(1-cos(q));
 else
  ss=linspace(0,4*(c.rectSide-2*c.circleRadius+pi*c.circleRadius/2),500);p=zeros(2,numel(ss));for k=1:numel(ss),p(:,k)=f16_rect_path(ss(k),c);end;pn=p(1,:);pe=p(2,:);
 end
 plot(ax,pe*.3048/1000,pn*.3048/1000,':','Color',[.4 .4 .4]);
 trail=plot(ax,NaN,NaN,'Color',[.02 .3 .48],'LineWidth',2);point=plot(ax,0,0,'^','MarkerSize',12,'MarkerFaceColor',[.83 .35 .06],'MarkerEdgeColor','none');
 xlabel(ax,'East (km)');ylabel(ax,'North (km)');title(ax,[name{1} ' reference and nonlinear F-16']);
 margin=1; xlim(ax,[min(pe) max(pe)]*.3048/1000+[-margin margin]);ylim(ax,[min(pn) max(pn)]*.3048/1000+[-margin margin]);
 ax3=nexttile;hold(ax3,'on');grid(ax3,'on');view(ax3,38,25);
 plot3(ax3,r.x(:,2)*.3048/1000,r.x(:,1)*.3048/1000,r.x(:,3)*.3048,':','Color',[.75 .75 .75]);
 trace3=plot3(ax3,NaN,NaN,NaN,'Color',[.02 .3 .48],'LineWidth',2);
 marker3=plot3(ax3,0,0,c.h0*.3048,'^','MarkerSize',12,'MarkerFaceColor',[.83 .35 .06]);
 xlabel(ax3,'East (km)');ylabel(ax3,'North (km)');zlabel(ax3,'Altitude (m)');zlim(ax3,[c.h0*.3048-15 c.h0*.3048+15]);
 title(tl,'F-16 autopilot demonstration');
 video=VideoWriter(fullfile(root,'demo',[name{1} '_flight.mp4']),'MPEG-4');video.FrameRate=12;video.Quality=85;open(video);
 indices=round(linspace(1,numel(r.t),240));
 for k=indices
  set(trail,'XData',r.x(1:k,2)*.3048/1000,'YData',r.x(1:k,1)*.3048/1000);set(point,'XData',r.x(k,2)*.3048/1000,'YData',r.x(k,1)*.3048/1000);
  set(trace3,'XData',r.x(1:k,2)*.3048/1000,'YData',r.x(1:k,1)*.3048/1000,'ZData',r.x(1:k,3)*.3048);set(marker3,'XData',r.x(k,2)*.3048/1000,'YData',r.x(k,1)*.3048/1000,'ZData',r.x(k,3)*.3048);
  title(ax3,sprintf('t = %.1f s    V = %.2f m/s    bank = %.1f deg',r.t(k),r.x(k,7)*.3048,rad2deg(r.x(k,4))));drawnow;
  writeVideo(video,getframe(f));
 end
 close(video);close(f);fprintf('Saved %s flight demonstration.\n',name{1});
end
end
