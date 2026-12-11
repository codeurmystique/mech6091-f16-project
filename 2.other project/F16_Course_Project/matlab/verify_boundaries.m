function e=verify_boundaries()
% Independent expected actuator and anti-windup boundary behaviour.
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);s=load(fullfile(root,'results/design.mat'));c=s.c;d=s.d;
hi=f16_actuator(c.upper,c.upper+ones(4,1)*1e6,c);lo=f16_actuator(c.lower,c.lower-ones(4,1)*1e6,c);
assert(all(hi==0 & lo==0),'F16:Boundary','Outward motion at stops must be zero');
mid=(c.upper+c.lower)/2;actual=f16_actuator(mid,c.upper,c);
expected=min(c.rate,(c.upper-mid)./c.tau);assert(norm(actual-expected,inf)<1e-12,'F16:Boundary','Rate limit calculation differs from physical bound');
% Select an integral that drives elevator far beyond its position boundary.
z=[1e8;0;0];ref=[c.h0;c.V0;0;0;0];[cmd,zd]=f16_control(d.x0,d.u0,z,ref,d,c);
Ki=blkdiag(d.Kilon,d.Kilat);raw=d.u0-Ki*z;correction=-Ki*zd;
residual=cmd-raw;e.antiwindup_alignment=dot(correction,residual);
assert(any(abs(residual)>0) && e.antiwindup_alignment>0,'F16:Boundary','Anti-windup must drive command toward the available input');
e.position_stop_max_motion=max(abs([hi;lo]));e.rate_max_error=norm(actual-expected,inf);e.status='PASS';
f=fopen(fullfile(root,'results/boundary_checks.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
fprintf('Actuator stops, rate limits and anti-windup direction PASS.\n');
end
