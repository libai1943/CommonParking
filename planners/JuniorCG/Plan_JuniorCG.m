function result=Plan_JuniorCG(c)
% Montemerlo et al., J Field Robotics 25 (2008) pp.584-586, Figs.16-17.
% Free-form planner. Steering controls are optimization variables. The path
% is propagated by exact constant curvature arcs, not a waypoint surrogate.
result=cp.EmptyResult('JuniorCG',c.id,'trajectory');o=hacg.Config();
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='seed_failure';return;end
c=cp.PlanningCase(c);g=hacg.PrepareGeometry(c);v=c.vehicle;t=c.task;
start=[t.x0 t.y0 t.theta0];goal=[t.xf t.yf t.thetaf];a=raw.primitives;
a=a(abs(a(:,1))>1.e-9,:);
[z,d,s,clock]=cp.TimeSampleArcs(start,a,v,400);
L=diff(s).*d;target=goal;target(3)=goal(3)+2*pi*round((z(end,3)-goal(3))/(2*pi));
k=diff(unwrap(z(:,3)))./L;
p=struct('movement',1,'curvature',.005,'clearance',.0002,'maxIterations',14,'tolerance',1e-5,'relativeStep',1e-7);
result.diagnostics=struct('settings',p,'clock',clock,'gear',d,'mileage',s,'initial_arcs',a,'k0',k);
[k,Q,J,ok]=fixEnd(start,target,L,k);
if ~ok||any(abs(k)>v.kappa_max)||~hacg.FootprintFree(Q,g,p.clearance)
 result.status.code='infeasible_initial_mesh';return
end
[f,w]=objective(k,L,v.lw,p);u=-tangent(w,J);hist=zeros(p.maxIterations+1,3);
hist(1,:)=[f norm(u,inf) 0];s0=f;stop='fixed_iteration_budget';
extended=cp.Budget('full');j=0;
while extended||j<p.maxIterations
 j=j+1;
 cp.Budget('check');w=tangent(w,J);
 if norm(w,inf)<p.tolerance,stop='gradient';break;end
 if dot(w,u)>=-1.e-10*norm(w)^2,u=-w;end
 slope=dot(w,u);alpha=min(.12,.05/norm(u,inf));found=false;
 for trial=1:24
  [h,H,A,ok]=fixEnd(start,target,L,k+alpha*u);
  if ok && all(abs(h)<v.kappa_max)
   [b,y]=objective(h,L,v.lw,p);
   if b<=f+1.e-4*alpha*slope && hacg.FootprintFree(H,g,p.clearance),found=true;break;end
  end
  alpha=alpha*.5;
 end
 if ~found,stop='no_feasible_descent_step';break;end
 k=h;Q=H;J=A;f=b;y=tangent(y,J);
 beta=max(0,dot(y,y-w)/max(dot(w,w),eps));
 u=tangent(-y+beta*u,J);w=y;
 hist(j+1,:)=[f norm(y,inf) alpha];
 if extended&&isfinite(f)&&f<s0&&numel(s)==400
  % The raw CG mesh is not a deliverable. Use the same reconstruction,
  % time profile and footprint test as the normal planner on each step.
  candidate=exportStep(result,c,g,L,k,'accepted_descent');
  if candidate.status.success
   candidate.solver.native_cost=f;
   candidate.solver.accepted_step=j;
   cp.Incumbent('set',candidate);cp.Budget('first');
  end
 end
 if alpha*abs(slope)<p.relativeStep*max(1,f),stop='small_step';break;end
end
if extended
 saved=cp.Incumbent('get');
 if ~isempty(saved),result=saved;result.status.message=stop;return;end
end
hist=hist(hist(:,1)>0,:);r=result.diagnostics;r.traces=hist;r.stop=stop;
r.final_k=k;r.nodes=Q;r.original_penalty=s0;r.final_penalty=f;r.reduction=1-f/s0;
result.diagnostics=r;
if ~(isfinite(f)&&f<s0&&numel(s)==400),result.status.code='no_cg_improvement';return;end
result=exportStep(result,c,g,L,k,stop);
end
function result=exportStep(result,c,g,L,k,stop)
% Use the shared CG geometry and bounded steering clock. Both the 400
% optimization positions and final equal-time output are tested below.
smooth=struct('primitives',[L k]);
try
 [path,mesh]=juniorOutput(c,smooth);
catch ex
 result.status.code='path_reconstruction_failed';result.status.message=ex.message;return;
end
result.diagnostics.optimization_mesh=mesh;
result.diagnostics.fitted=path;
result.trajectory=hacg.Profile(path,c.vehicle,400,false);
if ~hacg.FootprintFree(mesh.poses,g,0)
 result.status.code='fitted_geometry_blocked';return;end
result.solver.success=true;result.status=struct('success',true,'code','control_cg','message',stop);
end
function h=tangent(y,A)
h=y-A'*(pinv(A*A',1.e-12)*(A*y));
end
function [k,Q,J,ok]=fixEnd(st,goal,L,k)
% Orthogonal correction of the three endpoint equalities. No endpoint snap.
ok=false;
for j=1:7
 [Q,J]=propagate(st,L,k);e=goal-Q(end,:);
 if norm(e,inf)<1e-9,ok=true;return;end
 if j<7,k=k+J'*(pinv(J*J',1.e-12)*e');end
end
end
function [Q,J]=propagate(st,L,k)
a=.5*L.*k;h=st(3)+[0;cumsum(2*a)];m=h(1:end-1)+a;
si=sin(m);co=cos(m);f=1-a.^2/6;df=-a/3;i=abs(a)>1e-5;
f(i)=sin(a(i))./a(i);df(i)=(cos(a(i))-f(i))./a(i);
x=st(1)+[0;cumsum(L.*f.*co)];y=st(2)+[0;cumsum(L.*f.*si)];Q=[x y h];
xk=.5*L.^2.*(df.*co-f.*si)-L.*(y(end)-y(2:end));
yk=.5*L.^2.*(df.*si+f.*co)+L.*(x(end)-x(2:end));J=[xk yk L]';
end
function [f,w]=objective(k,L,b,p)
phi=atan(b*k);change=diff([0;phi]);
f=p.movement*sum(change.^2)+p.curvature*sum(abs(L).*k.^2);
w=2*p.movement*(change-[change(2:end);0]).*b./(1+(b*k).^2)+2*p.curvature*abs(L).*k;
end
