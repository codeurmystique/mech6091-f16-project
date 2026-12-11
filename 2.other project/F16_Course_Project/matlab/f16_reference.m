function ref=f16_reference(t,x,c)
% ref=[altitude_ft speed_ft_s bank_rad heading_rad path_error_ft].
wrap=@(a)atan2(sin(a),cos(a)); h=c.h0; V=c.V0; bank=0; chi=0; err=0; course=f16_course(x);
switch c.name
 case 'inner_step'
  % Pure inner-loop linear-controller comparison: prescribed h/V/bank only.
  % Course/path fields are unused in this experiment; no outer guidance acts.
  if t>=5,h=h+c.altStep;end
  if t>=30,bank=deg2rad(5);end
 case {'step','step_noise','step_filtered','step_uncertain','step_large'}
  if t>=5,h=h+c.altStep;end
  if t>=30,chi=c.headingStep;end
  bank=atan(V/(c.g*c.guidanceTime)*wrap(chi-course));
 case 'circle'
  R=c.circleRadius; radial=[x(1);x(2)-R];rho=norm(radial);err=rho-R;
  chi=atan2(radial(2),radial(1))+pi/2+atan(4*err/R);
  bank=atan(V^2/(c.g*R))+atan(V/(c.g*c.guidanceTime)*wrap(chi-course));
 case 'rectangle'
  % Rounded corner route: 4 straights and four tangent quarter circles.
  % Starts at north-going tangent of first straight; continuous tangent.
  [~,chi,kappa,err]=f16_rect_guidance(x,c);
  chi=chi-atan(err/(V*c.guidanceTime));
  bank=atan(V^2*kappa/c.g)+atan(V/(c.g*c.guidanceTime)*wrap(chi-course));
 otherwise,error('F16:Reference','Unknown command %s',c.name);
end
bank=min(c.bankLimit,max(-c.bankLimit,bank));ref=[h;V;bank;chi;err];
end
