function [point,chi,kappa,err]=f16_rect_guidance(x,c)
% Nearest point over four line segments and four circular corner fillets.
pos=x(1:2);L=c.rectSide;R=c.circleRadius;D=L-2*R;
starts=[0 D+R D -R;0 R D+2*R D+R];
best=inf;point=zeros(2,1);chi=0;kappa=0;
for k=0:3
 h=k*pi/2;v=[cos(h);sin(h)];normal=[-sin(h);cos(h)];start=starts(:,k+1);
 p=start+min(D,max(0,dot(pos-start,v)))*v;
 consider(p,h,0);
 center=start+D*v+R*normal;delta=pos-center;
 angle=mod(atan2(dot(delta,v),dot(delta,-normal)),2*pi);
 if angle>pi/2
  if norm(pos-(center-R*normal))<norm(pos-(center+R*v)),angle=0;else,angle=pi/2;end
 end
 p=center+R*(sin(angle)*v-cos(angle)*normal);consider(p,h+angle,1/R);
end
err=dot([-sin(chi);cos(chi)],pos-point);
 function consider(p,h,kap)
  distance=norm(pos-p);if distance<best,best=distance;point=p;chi=h;kappa=kap;end
 end
end
