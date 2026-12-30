function result=FitArcChain(c,P)
% Fit and time each same-gear run of the arc chain returned by the search.
result=cp.EmptyResult('BetaPark',c.id,'trajectory');
P=P(abs(P(:,1))>1e-8,:);cuts=[1;1+find(diff(sign(P(:,1)))~=0);size(P,1)+1];
N=numel(cuts)-1;v=c.vehicle;x0=[c.task.x0 c.task.y0 c.task.theta0];
runs=cell(N,1);diagnostics=cell(N,1);
for j=1:N
 J=P(cuts(j):cuts(j+1)-1,:);len=sum(abs(J(:,1)));g=sign(J(1,1));
 cap=.36;rho=max(abs(J(:,2)));if rho>1e-9,cap=min(cap,2/(3*rho)*acos(min(1,rho/v.kappa_max)));end
 % Spacing limit from the paper for the curve-radius bound. Test the actual
 % body and curvature on the new geometry, shrinking only the spacing.
 accepted=false;q=[];ok=false;attempts=0;
 for delta=cap*[1 .75 .5 .35 .25 .15 .10 .06]
  if delta<1e-6,break;end
  attempts=attempts+1;
  q=blend(x0,J,len,g,delta,v);ok=parking.FootprintClearance([q.x q.y q.theta],c);
  if max(abs(q.phi))<=v.phimax+1e-8 && ok,accepted=true;break;end
 end
 if attempts==0
  % The spacing bound is below the smallest allowed trial. No fit exists
  % for this run, so there is no steering or clearance result to report.
  diagnostics{j}=struct('run',j,'length',len,'cap',cap,'rho',rho,'attempts',0);
  result.diagnostics.runs=diagnostics;
  result.status.code='spline_spacing_exhausted';
  result.status.message=jsonencode(diagnostics{j});
  return
 end
 diagnostics{j}=struct('length',len,'maxphi',max(abs(q.phi)),'bodyFree',ok,'spacing',q.h);
 result.diagnostics.runs=diagnostics;
 if ~accepted,result.status.code='no_admissible_spline';result.status.message=jsonencode(diagnostics{j});return;end
 runs{j}=q;x0=[q.x(end),q.y(end),q.theta(end)];
end
out=[0 c.task.x0 c.task.y0 c.task.theta0 0 0 0 0];
for j=1:N
 q=runs{j};D=q.phi(1)-out(end,6);
 if abs(D)>1e-10
  dt=abs(D)/v.wmax;count=ceil(dt/.02);H=(1:count)'/count;
  out=[out;out(end,1)+dt*H,repmat(out(end,2:4),count,1),zeros(count,1),out(end,6)+H*D,zeros(count,1),ones(count,1)*D/dt];
 end
 % The true derivative cap at the steering gear replaces empirical estimates
 % specific to the two circular arcs of the original parking example.
 ds=diff(q.s);cap=min(v.vmax,v.wmax*ds./max(abs(diff(q.phi)),1e-12));
 speed=min([0;cap],[cap;0]);
 for k=2:numel(speed),speed(k)=min(speed(k),sqrt(speed(k-1)^2+2*v.a_accel*ds(k-1)));end
 for k=numel(speed)-1:-1:1,speed(k)=min(speed(k),sqrt(speed(k+1)^2+2*v.a_brake*ds(k)));end
 dt=2*ds./(speed(1:end-1)+speed(2:end));sgn=q.gear;
 out=[out;out(end,1)+cumsum(dt),q.x(2:end),q.y(2:end),q.theta(2:end),sgn*speed(2:end),q.phi(2:end),sgn*diff(speed)./dt,diff(q.phi)./dt];
end
assert(all(isfinite(out),'all')&&all(diff(out(:,1))>0)&&max(abs(out(:,8)))<=v.wmax+1e-7);
result.trajectory=struct('t',out(:,1),'x',out(:,2),'y',out(:,3),'theta',out(:,4),'v',out(:,5),'phi',out(:,6),'a',out(:,7),'omega',out(:,8));
result.diagnostics.primitives=P; result.diagnostics.curves=runs;
result.solver.success=true;result.status=struct('success',true,'code','spline_generated','message','All gear runs have admissible cubic splines.');
end

function q=blend(x0,J,L,gear,delta,v)
n=max(5,ceil(L/delta));h=L/n;V=cp.ArcPose(x0,J,(0:n)'*h);
% General phantom vertices of Eq (19). At a gear boundary use the true
% one-sided curvature, so a change of steer is executed at rest.
T=gear*h*[cos(V([1 end],3)) sin(V([1 end],3))];
D=h^2*J([1 end],2).*[-sin(V([1 end],3)) cos(V([1 end],3))];
A=V(1,1:2);B=V(end,1:2);
C=[A-T(1,:)+D(1,:)/3;A-D(1,:)/6;A+T(1,:)+D(1,:)/3;V(3:end-2,1:2);B-T(2,:)+D(2,:)/3;B-D(2,:)/6;B+T(2,:)+D(2,:)/3];
assert(size(C,1)==n+3);
% Evaluate cubic basis and both derivatives analytically.
m=max(12,ceil(h/.012));w=(0:n*m)'/m;i=min(n,1+floor(w));u=w-i+1;
D0=C(i,:);D1=C(i+1,:);D2=C(i+2,:);D3=C(i+3,:);
a=(-D0+3*D1-3*D2+D3)/6;b=(D0-2*D1+D2)/2;cc=(D2-D0)/2;dd=(D0+4*D1+D2)/6;
X=((a.*u+b).*u+cc).*u+dd;dX=(3*a.*u+2*b).*u+cc;ddX=6*a.*u+2*b;
theta=unwrap(atan2(gear*dX(:,2),gear*dX(:,1)));theta=theta+2*pi*round((x0(3)-theta(1))/(2*pi));
k=gear*(dX(:,1).*ddX(:,2)-dX(:,2).*ddX(:,1))./(sum(dX.^2,2).^(3/2));
q=struct('x',X(:,1),'y',X(:,2),'theta',theta,'phi',atan(v.lw*k),'s',[0;cumsum(vecnorm(diff(X),2,2))],'gear',gear,'h',h,'vertices',C);
end
