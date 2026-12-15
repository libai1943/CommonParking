function [z,ctx,raw]=Initialize(c,o)
cp.Budget('check');
raw=cp.InitialSearch(c,o.search);z=[];ctx=[];if ~raw.success,return;end
q=cp.UniformStoppedSeed(c,raw,o.nodes);ctx=indpark.Context(c,o);
ctx.goal(3)=ctx.goal(3)+2*pi*round((q.theta(end)-ctx.goal(3))/(2*pi));
ctx.reference=[q.x(1:end-1)+q.x(2:end),q.y(1:end-1)+q.y(2:end),q.theta(1:end-1)+q.theta(2:end)]'/2;
stretch=1.15;
Y=[q.x,q.y,q.theta,q.v/stretch,q.phi,zeros(o.nodes,5)]';z=[Y(:);log(stretch*q.t(end))];z=indpark.GuessCostates(z,ctx);
end
