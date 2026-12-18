function q=RateBoundedSeed(c,raw,N)
% The initial search can jump in steering. A solver differentiating its
% steering samples needs a finite-rate guess on its own uniform time grid.
% Re-integrate the curvature and match the endpoints of every gear segment.
% No conjugate gradient iterations or changes to the task are involved.
band=hacg.ContinuousPath(c,raw);
% The warm start reserves uniform intervals for steering at rest.
% The optimized terminal steering angle remains a free decision variable.
v=c.vehicle;test=hacg.Profile(band,v,N,false);
T=test.t(end);phi=test.phi(end);tail=abs(phi)/v.wmax;
m=ceil((N-1)*tail/(T+tail));
q=hacg.Profile(band,v,N-m,false);
h=T/(N-m-1);
if m>0
 for key={'x','y','theta'}
  f=key{1};q.(f)=[q.(f);repmat(q.(f)(end),m,1)];
 end
 q.v=[q.v;zeros(m,1)];
 q.phi=[q.phi;phi*(1-(1:m)'/m)];
end
q.phi([1 end])=0;q.v([1 end])=0;q.t=(0:N-1)'*h;
q.a=[diff(q.v)/h;0];q.omega=[diff(q.phi)/h;0];
assert(q.phi(1)==0 && q.phi(end)==0 && all(isfinite(q.t)));
assert(numel(q.t)==N && max(abs(diff(q.phi)./diff(q.t)))<=c.vehicle.wmax+1.e-6);
assert(max(abs(diff(q.v)./diff(q.t)))<=c.vehicle.amax+1.e-6);
end
