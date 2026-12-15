function [Q,t,E,controlIndex]=Rollout(q,U,duration,sgn,v,step)
cp.Budget('check');
duration=duration(:);count=ceil(duration/step);
controlIndex=repelem((1:size(U,1))',count);
controlIndex=controlIndex(:);
lengths=duration./count;
steps=lengths(controlIndex);
steps=steps(:);
t=[0;cumsum(steps)];
if nargout>2
 [Q,E]=kdf.Flow(q,U(controlIndex,1),U(controlIndex,2),sgn*steps,v.lw,controlIndex);
else
 Q=kdf.Flow(q,U(controlIndex,1),U(controlIndex,2),sgn*steps,v.lw);
end
end
