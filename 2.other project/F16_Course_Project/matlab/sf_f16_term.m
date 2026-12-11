function sf_f16_term(block)
% Stateless Level-2 blocks expose loads and rigid-body terms in Simulink.
setup(block);
end
function setup(b)
b.NumDialogPrms=2;mode=b.DialogPrm(1).Data;
switch mode
 case 'aero',nin=16;nout=6;
 case 'gravity',nin=12;nout=3;
 case 'thrust',nin=4;nout=3;
 case 'rigidbody',nin=18;nout=12;
 case 'actuator',nin=8;nout=4;
 case 'mex',nin=16;nout=12;
 otherwise,error('F16:Block','Unknown term');
end
b.NumInputPorts=1;b.NumOutputPorts=1;b.SetPreCompInpPortInfoToDynamic;b.SetPreCompOutPortInfoToDynamic;
b.InputPort(1).Dimensions=nin;b.InputPort(1).DirectFeedthrough=true;b.OutputPort(1).Dimensions=nout;
b.InputPort(1).SamplingMode='Sample';b.OutputPort(1).SamplingMode='Sample';
b.SampleTimes=[0 0];b.SimStateCompliance='DefaultSimState';b.RegBlockMethod('Outputs',@outputs);
end
function outputs(b)
c=b.DialogPrm(2).Data;v=b.InputPort(1).Data;
switch b.DialogPrm(1).Data
 case 'aero',[F,M]=f16_aero(v(1:12),v(13:16),c,~c.correctCzq);out=[F;M];
 case 'gravity',out=c.mass*c.massScale*c.g*[-sin(v(5));cos(v(5))*sin(v(4));cos(v(5))*cos(v(4))];
 case 'thrust',out=[v(1);0;0];
 case 'rigidbody',out=f16_rigidbody(v(1:12),v(13:15),v(16:18),c);
 case 'actuator',out=f16_actuator(v(1:4),v(5:8),c);
 case 'mex',cc=c;cc.backend='mex';out=f16_rhs(v(1:12),v(13:16),cc);
end
b.OutputPort(1).Data=out;
end
