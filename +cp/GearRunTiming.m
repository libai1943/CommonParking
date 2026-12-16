function q=GearRunTiming(c,raw,N,uniform)
% Warm start only. Signed circular primitives define both heading and steer.
% The steering signal has jumps. omega=0 on the interiors of the arcs and
% is not a finite-difference certificate at a jump. No stops within a gear.
v=c.vehicle;P=raw.primitives;P=P(abs(P(:,1))>1e-10,:);
assert(~isempty(P));sg=sign(P(:,1));cuts=[1;find(diff(sg)~=0)+1;size(P,1)+1];
pos=[0;cumsum(abs(P(:,1)))];L=diff(pos(cuts));g=sg(cuts(1:end-1));K=numel(L);
profiles=cell(K,1);dur=zeros(K,1);
for j=1:K
 cap=v.v_forward;if g(j)<0,cap=v.v_reverse;end
 profiles{j}=cpe.LongitudinalProfile(L(j),cap,v.a_accel,v.a_brake);
 dur(j)=profiles{j}.tf;
end
% Shortest uniform step for which every change of gear is a sample.
lo=sum(dur)/(N-1);hi=lo;assert(N-1>=2*K);
while sum(max(2,ceil(dur/hi)))>N-1,hi=2*hi;end
for j=1:56
 h=(lo+hi)/2;if sum(max(2,ceil(dur/h)))>N-1,lo=h;else,hi=h;end
end
h=hi*(1+1e-12);num=max(2,ceil(dur/h));
while sum(num)<N-1,[~,j]=max(dur./num);num(j)=num(j)+1;end
t=(0:N-1)'*h;edges=[0;cumsum(num)];
s=zeros(N,1);vel=s;acc=s;
for j=1:K
 k=edges(j)+1:edges(j+1)+1;factor=h*num(j)/dur(j);
 [x,u,a]=cpe.LongitudinalAt(profiles{j},linspace(0,dur(j),num(j)+1)');
 s(k)=pos(cuts(j))+x;s(k(end))=pos(cuts(j+1));
 vel(k)=g(j)*u/factor;acc(k)=g(j)*a/factor^2;
end
vel(edges+1)=0;
[xyz,kap]=cp.ArcPose([c.task.x0 c.task.y0 c.task.theta0],P,s);
phi=atan(v.lw*kap);
% Wheel angle at rest does not set spatial curvature. Start straight and
% accommodate solvers whose endpoint steering is fixed at zero.
phi([1 end])=0;acc([1 end])=0;
assert(max(abs(phi))<=v.phimax+1e-7 && all(diff(s)>0));
q=struct('t',t,'x',xyz(:,1),'y',xyz(:,2),'theta',xyz(:,3),'v',vel,'phi',phi,'a',acc,'omega',zeros(N,1));
end
