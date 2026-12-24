function result=Plan_ReducedSeed(c)
% Guo et al. IEEE T-IV, Problems 4 and 5 for one supplied homotopy.
cp.Budget('check');
o=triangle.Config();o.eliminateCorners=true;o.nodes=400;o.areaMargin=.03;
o.guessBox=.005;o.radius=4;o.interior=.001;
result=cp.EmptyResult('ReducedSeed',c.id,'trajectory');
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='search_failed';result.status.message='Shared initialization failed.';return;end
s=cp.OptimizationSeed(c,raw,o.nodes);v=c.vehicle;N=o.nodes;K=N-1;
% Signed steps (reverse uses reversed curvature bounds).
d=diff(s.x).*cos(s.theta(1:K))+diff(s.y).*sin(s.theta(1:K));
dir=sign(d);dir(dir==0)=1;d(1)=0;
q0=[s.x;s.y;unwrap(s.theta);d];L=length(q0);
D=sparse([1:K,1:K],[1:K,2:N],[-ones(1,K),ones(1,K)],K,N);
I=speye(K);B=[I sparse(K,1)];Z=sparse(K,N);
diagk=@(q)spdiags(q(:),0,K,K);
t=s.theta(1:K);cx=cos(t);cy=sin(t);
F=[D Z diagk(d.*cy)*B -diagk(cx);Z D -diagk(d.*cx)*B -diagk(cy)];
e=[diff(s.x)-d.*cx;diff(s.y)-d.*cy];
kappa=(tan(v.phimax)/v.lw-o.interior);
G=[Z Z D -kappa*diagk(dir);Z Z -D -kappa*diagk(dir)];
% Unknowns are the increment, the linearized L1 defect, and the L1 trust-region slacks.
A=[F -speye(2*K) sparse(2*K,L);-F -speye(2*K) sparse(2*K,L); ...
   G sparse(2*K,2*K+L);speye(L) sparse(L,2*K) -speye(L); ...
   -speye(L) sparse(L,2*K) -speye(L);sparse(1,L+2*K) sparse(ones(1,L))];
b=[-e;e;-G*q0;zeros(2*L,1);o.radius];
cost=[zeros(L,1);ones(2*K,1);zeros(L,1)];
% Critical point corridors stay in free space around the public path.
[ok,gap]=parking.FootprintClearance([s.x s.y s.theta],c,0);
if ~ok,result.status.code='seed_blocked';result.status.message='Seed is not clear.';return;end
box=min(o.guessBox+zeros(N,1),max(0,gap(:))/4);
ceil_d=max(.2,max(abs(d))*1.1);lower=[-box;-box;-inf(N,1);min(0,dir*ceil_d)-d];upper=[box;box;inf(N,1);max(0,dir*ceil_d)-d];
% A heading trust bound keeps the swept vertex offset inside the remaining gap.
R=hypot(v.lw+v.lf,v.lb/2);ang=min(.08,.5*max(0,gap(:))/R);lower(2*N+1:3*N)=-ang;upper(2*N+1:3*N)=ang;
ends=[1 N N+1 2*N 2*N+1 3*N 3*N+1];lower(ends)=0;upper(ends)=0;
params=optimoptions('linprog','Display','none','ConstraintTolerance',1e-8);
[inc,fval,flag,out]=linprog(cost,A,b,[],[],[lower;zeros(2*K+L,1)],[upper;inf(2*K+L,1)],params);
result.diagnostics=struct('options',o,'lp_exitflag',flag,'lp_message',out.message,'lp_objective',fval,'seed',s);
if flag~=1||max(A*inc-b)>1e-6,result.status.code='lp_failed';result.status.message=out.message;return;end
q=q0+inc(1:L);u=q(3*N+1:end);theta=q(2*N+1:3*N);dt=diff(theta);moving=abs(u)>1e-7;
if max(abs(dt(~moving)),[],'all')>1e-6,result.status.code='zero_step';result.status.message='Heading change at zero distance.';return;end
phi=zeros(N,1);phi(find(moving))=atan(v.lw*dt(moving)./u(moving));phi(end)=phi(K);
% Eq. 14: least common step with strict rate/speed/acceleration margins.
u=[u;0];h=max([max(abs(diff(phi)))/(v.wmax-o.interior);max(abs(u))/(v.vmax-o.interior);sqrt(max(abs(diff(u)))/(v.amax-o.interior))]);
initial=struct('x',q(1:N),'y',q(N+1:2*N),'theta',theta,'phi',phi,'t',(0:K)'*h,'v',u/h);
result.diagnostics.reduced=initial;result.diagnostics.linear_L1_before=norm(e,1);
result.diagnostics.actual_L1_after=norm([diff(initial.x)-u(1:K).*cos(theta(1:K));diff(initial.y)-u(1:K).*sin(theta(1:K))],1);
result.diagnostics.maximumAngle=max(abs(phi));result.diagnostics.maxRate=max(abs(diff(phi)))/h;
if max(abs(phi))>v.phimax+1e-6,result.status.code='steering_bound';result.status.message='Reconstructed steering bound violation.';return;end
[ok,checkGap]=parking.FootprintClearance([initial.x initial.y initial.theta],c,0);
result.diagnostics.seedMinimumGap=min(checkGap);
if ~ok,result.status.code='reduced_seed_contact';result.status.message='Reduced seed did not clear planning obstacles.';return;end
o=cp.ApplyBudget(o);
[q,solver,n]=ds71.Solve(c,initial,o);result.solver=solver;result.diagnostics.native=n;
if ~isempty(q),result.trajectory=q;end
if solver.success,result.status=struct('success',true,'code','solved','message','Reduced LP and time restoration followed by full optimization.');
else,result.status.code='optimization_failed';result.status.message=solver.message;end
end
