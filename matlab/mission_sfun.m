function mission_sfun(block)
% Level-2 Simulink wrapper for the documented sampled mission dynamics.
block.NumInputPorts=0;block.NumOutputPorts=1;
block.SetPreCompOutPortInfoToDynamic;block.OutputPort(1).Dimensions=22;
block.OutputPort(1).DatatypeID=0;block.OutputPort(1).Complexity='Real';
block.OutputPort(1).SamplingMode='Sample';
block.SampleTimes=[.01 0];block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@init);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Update',@update);
end
function post(block)
block.NumDworks=1;block.Dwork(1).Name='mission_state';block.Dwork(1).Dimensions=13;
block.Dwork(1).DatatypeID=0;block.Dwork(1).Complexity='Real';block.Dwork(1).UsedAsDiscState=true;
end
function init(block)
[~,x]=mission_plant(0,[],[],0);block.Dwork(1).Data=x;
end
function output(block)
block.OutputPort(1).Data=mission_plant(block.CurrentTime,block.Dwork(1).Data,[],3);
end
function update(block)
block.Dwork(1).Data=mission_plant(block.CurrentTime,block.Dwork(1).Data,[],2);
end
