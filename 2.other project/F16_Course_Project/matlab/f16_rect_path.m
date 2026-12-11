function [pos,chi,kappa]=f16_rect_path(s,c)
% Rectangle with physically flyable circular fillets; units ft/rad.
L=c.rectSide;R=c.circleRadius;straight=L-2*R;arc=pi*R/2;
perimeter=4*(straight+arc);s=mod(s,perimeter);
k=floor(s/(straight+arc)); local=s-k*(straight+arc);
heading=k*pi/2;
starts=[0 straight+R straight -R;0 R straight+2*R straight+R];
base=starts(:,k+1); direction=[cos(heading);sin(heading)];normal=[-sin(heading);cos(heading)];
if local<=straight,pos=base+local*direction;chi=heading;kappa=0;
else
 angle=(local-straight)/R;center=base+straight*direction+R*normal;
 pos=center+R*(sin(angle)*direction-cos(angle)*normal);chi=heading+angle;kappa=1/R;
end
end
