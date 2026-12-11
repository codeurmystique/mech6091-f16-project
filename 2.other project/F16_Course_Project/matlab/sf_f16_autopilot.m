function sf_f16_autopilot(block)
setup(block);
end
function setup(b)
b.NumDialogPrms=2;c=b.DialogPrm(2).Data;
b.NumInputPorts=1;b.NumOutputPorts=2;b.SetPreCompInpPortInfoToDynamic;b.SetPreCompOutPortInfoToDynamic;
b.InputPort(1).Dimensions=16;b.InputPort(1).DirectFeedthrough=true;
b.OutputPort(1).Dimensions=4;b.OutputPort(2).Dimensions=5;
b.InputPort(1).SamplingMode='Sample';b.OutputPort(1).SamplingMode='Sample';b.OutputPort(2).SamplingMode='Sample';
b.SampleTimes=[c.Ts 0];b.SimStateCompliance='DefaultSimState';
b.RegBlockMethod('PostPropagationSetup',@post);b.RegBlockMethod('InitializeConditions',@initial);
b.RegBlockMethod('Outputs',@outputs);b.RegBlockMethod('Update',@update);
end
function post(b)
b.NumDworks=2;
b.Dwork(1).Name='IntegralError';b.Dwork(1).Dimensions=3;b.Dwork(1).DatatypeID=0;b.Dwork(1).Complexity='Real';b.Dwork(1).UsedAsDiscState=true;
b.Dwork(2).Name='FilteredMeasurement';b.Dwork(2).Dimensions=12;b.Dwork(2).DatatypeID=0;b.Dwork(2).Complexity='Real';b.Dwork(2).UsedAsDiscState=true;
end
function initial(b)
d=b.DialogPrm(1).Data;b.Dwork(1).Data=zeros(3,1);b.Dwork(2).Data=d.x0;
end
function [cmd,dz,measured,ref]=calculate(b)
d=b.DialogPrm(1).Data;c=b.DialogPrm(2).Data;v=b.InputPort(1).Data;measured=v(1:12);
if c.noise
 k=min(size(c.noiseData,1),round(b.CurrentTime/c.Ts)+1);measured=measured+c.noiseData(k,:)';
end
if c.filter
 xf=b.Dwork(2).Data;del=measured-xf;del(4:6)=atan2(sin(del(4:6)),cos(del(4:6)));
 measured=xf+c.Ts/(c.filterTau+c.Ts)*del;
end
ref=f16_reference(b.CurrentTime,measured,c);[cmd,dz]=f16_control(measured,v(13:16),b.Dwork(1).Data,ref,d,c);
end
function outputs(b)
[cmd,~,~,ref]=calculate(b);b.OutputPort(1).Data=cmd;b.OutputPort(2).Data=ref;
end
function update(b)
[~,dz,xf]=calculate(b);c=b.DialogPrm(2).Data;
b.Dwork(1).Data=b.Dwork(1).Data+c.Ts*dz;b.Dwork(2).Data=xf;
end
