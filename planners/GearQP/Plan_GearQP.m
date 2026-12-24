function result=Plan_GearQP(c)
% Li et al. TVT 75(2), Secs. III-B, IV and Appendix A.
cp.Budget('check');
o=triangle.Config();o.eliminateCorners=true;o.nodes=400;
o.jerk=2;o.gap=.006;o.step=.01;o.extent=.18;o.minRun=.01;o.preferred=4;o.mu=.7;
result=cp.EmptyResult('GearQP',c.id,'trajectory');
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='search_failed';result.status.message='Shared initialization failed.';return;end
[s,opt,H]=spatial(c,raw,o);
result.diagnostics=struct('options',o,'initial',s,'spatialQP',{H});
if isempty(s),result.status.code='speed_qp_failed';result.status.message='No feasible squared-speed profile.';return;end
[B,ok]=corridors(c,s,o);result.diagnostics.boxes=B;
if ~ok,result.status.code='blocked_corner';result.status.message='The seed corners do not meet the required separation.';return;end
o.opt=opt;o.boxes=B;o=cp.ApplyBudget(o);
[q,solver,n]=g180.Solve(c,s,o);result.diagnostics.gears=opt;
if solver.success
 h=q.t(end)/399;u=opt.starts;g=opt.gear;
 rates=diff(q.a)/h;n.peakJerk=max(abs(rates));
 D=[0;cumsum(h*q.v(1:end-1))];n.lengths=diff(D(u)).*g;
 bad=0;
 for j=1:length(g),bad=max(bad,max(-q.v(u(j):u(j+1))*g(j)));end
 n.wrongDirection=bad;
 corners=reshape(n.corners,400,2,4);X=reshape(corners(:,1,:),400,4);Y=reshape(corners(:,2,:),400,4);
 n.boxViolation=max([B(:,1)-X(:);X(:)-B(:,2);B(:,3)-Y(:);Y(:)-B(:,4);0]);
 solver.success=bad<1e-6&&n.boxViolation<1e-6&&min(n.lengths)>=o.minRun-1e-6&&n.peakJerk<=o.jerk+1e-6;
end
result.solver=solver;result.diagnostics.native=n;
if ~isempty(q),result.trajectory=q;end
if solver.success,result.status=struct('success',true,'code','solved','message','Gear-constrained NLP solved after squared speed QP.');
else,result.status.code='optimization_failed';result.status.message=solver.message;end
end

function [s,opt,H]=spatial(c,raw,o)
s=[];opt=[];v=c.vehicle;P=raw.primitives;P=P(abs(P(:,1))>1e-10,:);
gear=sign(P(:,1));b=[1;find(diff(gear)~=0)+1;size(P,1)+1];pos=[0;cumsum(abs(P(:,1)))];L=diff(pos(b));g=gear(b(1:end-1));K=length(L);H=cell(K,1);
T=zeros(K,1);a=[c.task.x0 c.task.y0 c.task.theta0];
for j=1:K
 m=max(5,ceil(L(j)/.2));ds=L(j)/m;sm=linspace(0,L(j),m+1)';
 [~,kappa]=cp.ArcPose(a,P,pos(b(j))+sm);
 vm=v.v_forward;if g(j)<0,vm=v.v_reverse;end
 V=min(vm^2*ones(m+1,1),o.mu*9.8./max(abs(kappa),1e-8));V([1 end])=0;
 D=diff(speye(m+1))/(2*ds);
 J=diff(D)*vm/ds;Q=speye(m+1)+D'*D;
 % Scale the same QP when the supplied path contains a very short gear run.
 scale=min(1,ds^2*o.jerk/vm);
 Q=scale*Q;
 % With V_0=V_m=0, bounded second differences imply a parabolic upper bound.
 i=(0:m)';lim=min(V/scale,i.*(m-i)*ds^2*o.jerk/vm/scale);
 [y,~,f]=quadprog(2*Q,-2*vm^2*ones(m+1,1),scale*[D;-D;J;-J],[ones(2*m,1)*v.amax;ones(2*m-2,1)*o.jerk],[],[],zeros(m+1,1),lim,[],optimoptions('quadprog','Display','none','ConstraintTolerance',1e-9));
 w=y*scale;
 fprintf('gear-QP: m=%d L=%f status=%d\n',m,L(j),f);
 if f~=1||max(abs(J*w))>o.jerk+1e-6||max(abs(D*w))>v.amax+1e-6,return;end
 vel=sqrt(max(0,w));vel([1 end])=0;
 tau=[0;cumsum(2*ds./(vel(1:end-1)+vel(2:end)))];
 if ~isfinite(tau(end)),return;end
 T(j)=tau(end);H{j}=struct('velocity',vel,'time',tau,'space',sm,'acc',D*w);
end
N=o.nodes;num=max(5,round(T/sum(T)*(N-1)));
while sum(num)>N-1
 j=find(num>5);[~,idx]=min(T(j)./num(j));num(j(idx))=num(j(idx))-1;
end
while sum(num)<N-1,[~,idx]=max(T./num);num(idx)=num(idx)+1;end
h=max(T./num);u=[1;1+cumsum(num)];arc=zeros(N,1);vel=arc;
for j=1:K
 I=u(j):u(j+1);p=H{j};t=linspace(0,T(j),num(j)+1)';
 ix=discretize(t,p.time);ix(end)=length(p.time)-1;dt=t-p.time(ix);
 arc(I)=pos(b(j))+p.space(ix)+p.velocity(ix).*dt+.5*p.acc(ix).*dt.^2;
 vel(I)=g(j)*(p.velocity(ix)+p.acc(ix).*dt)*T(j)/(h*num(j));
end
vel(u)=0;arc(u)=pos(b);[q,k]=cp.ArcPose(a,P,arc);
phi=atan(v.lw*k);phi(1)=0;s=struct('x',q(:,1),'y',q(:,2),'theta',q(:,3),'t',(0:N-1)'*h,'v',vel,'phi',phi);
opt=struct('starts',u,'gear',g);
end
function [B,ok]=corridors(c,s,o)
v=c.vehicle;ang=s.theta;axes=[v.lw+v.lf v.lw+v.lf -v.lr -v.lr];width=v.lb/2*[1 -1 -1 1];
x=s.x+cos(ang)*axes-sin(ang)*width;y=s.y+sin(ang)*axes+cos(ang)*width;
B=[x(:) x(:) y(:) y(:)];p=parking.PolygonData(c);ok=all(cp.BoxObstacleDistance(B,p)>o.gap);if ~ok,return;end
active=true(size(B));step=[-1 1 -1 1]*o.step;
for k=1:ceil(o.extent/o.step)
 for j=[4 1 3 2]
  f=find(active(:,j));if isempty(f),continue;end
  q=B(f,:);q(:,j)=q(:,j)+step(j);good=cp.BoxObstacleDistance(q,p)>o.gap;
  B(f(good),j)=q(good,j);active(f(~good),j)=false;
 end
end
end
