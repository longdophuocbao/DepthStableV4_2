function field_source44(block)
% A variable sample time source. Request the next hit from the saved MCU clock.
block.NumDialogPrms=1;
block.DialogPrmsTunable={'Nontunable'};
block.NumInputPorts=0;
block.NumOutputPorts=1;
block.OutputPort(1).Dimensions=12;
block.OutputPort(1).DatatypeID=0;
block.OutputPort(1).SamplingMode='Sample';
block.OutputPort(1).Complexity='Real';
block.SampleTimes=[-2 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('Outputs',@output);
end
function output(b)
data=b.DialogPrm(1).Data;
lo=1;hi=size(data,1);
while lo<hi
    mid=ceil((lo+hi)/2);
    if data(mid,1)<=b.CurrentTime+1e-10
        lo=mid;
    else
        hi=mid-1;
    end
end
b.OutputPort(1).Data=data(lo,2:end).';
if lo<size(data,1)
    b.NextTimeHit=data(lo+1,1);
else
    b.NextTimeHit=b.CurrentTime+1;
end
end

