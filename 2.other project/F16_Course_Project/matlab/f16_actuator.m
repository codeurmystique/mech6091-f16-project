function da=f16_actuator(a,cmd,c)
% Position and rate limits inside dynamics, rather than clip logged outputs.
target=min(c.upper,max(c.lower,cmd));
da=min(c.rate,max(-c.rate,(target-a)./c.tau));
da(a<=c.lower & da<0)=0;da(a>=c.upper & da>0)=0;
end
