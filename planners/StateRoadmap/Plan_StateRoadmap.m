function result=Plan_StateRoadmap(c)
% Tazaki, Okuda & Suzuki, IEEE T-IV 2(4), 2017, pp. 298-307.
% DOI 10.1109/TIV.2017.2769882. Local reconstruction in CommonParking.
c=cp.PlanningCase(c);t=c.task;q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];g=hacg.PrepareGeometry(c);
result=cp.EmptyResult('StateRoadmap',c.id,'path');
P=struct('minChord',.18,'maxPhi',pi/3-.01,'rho',.042,'depth',2,'epsilon',.20, ...
 'curvatureFraction',.973,'separation',.100,'samples',20,'radius',[3.79 5.2], ...
 'steerGrid',[8 17 24 30 40 45 60 75 90],'tangentOffset',[-.70 0 1.1],'longitudinal',[-3 -2 -1 -.55 .55 1 2 3]);
G=roadGuides(q0,qf,P);m=roadClear(G(:,1:3),g);
ix=m > P.separation;ix(1:2)=true;G=G(ix,:);n=size(G,1);
result.diagnostics=struct('settings',P,'guideways',G);
% Start and goal have their own zero-length guidelines (Sec. III E).
% A transition and its reverse are equivalent after reversing gear.
[i,j]=find(triu(true(n),1));pairs=[i j];M=2^P.depth;
start=(1:n)'*M-M+1;nodeCount=n*M;E=zeros(0,5);counts=zeros(P.depth+1,4);
for mode=1:2
 R=[pairs,repmat([0 0 1],size(pairs,1),1)]; % [p,p',v_min,v'_min,width]
 for level=0:P.depth
  if isempty(R),break;end
  cp.Budget('check');counts(level+1,1)=counts(level+1,1)+size(R,1);
  [valid,maybe,len]=roadIntervals(G,R,mode,c.vehicle,g,P);
  counts(level+1,2)=counts(level+1,2)+nnz(valid);
  B=R(valid,:);cost=len(valid);w=M/2^level;
  % Partition all accepted transitions onto their common leaf refinement.
  % Overlap at a junction is enforced by equality of the represented cell.
  if ~isempty(B)
   [x,y]=ndgrid(0:w-1,0:w-1);x=x(:)';y=y(:)';
   u=start(B(:,1))+round(B(:,3)*M)+x;v=start(B(:,2))+round(B(:,4)*M)+y;
   u(B(:,1)<=2,:)=start(B(B(:,1)<=2,1))*ones(1,w^2);
   v(B(:,2)<=2,:)=start(B(B(:,2)<=2,2))*ones(1,w^2);
   E=[E;u(:),v(:),repmat(cost,w^2,1),repmat(mode,numel(u),1),repmat(level,numel(u),1)]; %#ok<AGROW>
  end
  if level>=P.depth,break;end
  B=R(maybe,:);if isempty(B),break;end
  % Algorithm 1 ambiguity mass for each directed guideline pair.
  [~,~,idx]=unique(B(:,1:2),'rows');f=accumarray(idx,B(:,5).^2);
  B=B(f(idx)>P.epsilon,:);counts(level+1,3)=counts(level+1,3)+size(B,1);
  R=zeros(0,5);
  for x=0:1,for y=0:1
   W=B(:,5)/2;R=[R;B(:,1:2) B(:,3)+x*W B(:,4)+y*W W]; %#ok<AGROW>
  end,end
 end
end
result.diagnostics.refinement=counts;result.diagnostics.edgeCount=size(E,1);
if isempty(E),result.status.code='roadmap_empty';return;end
% Keep the cheapest realizable transition for each pair of leaf cells.
E=sortrows(E,[1 2 3]);[~,keep]=unique(E(:,1:2),'rows','stable');E=E(keep,:);
notify=[];if cp.Budget('full'),notify=@retain;end
[ids,k]=roadBidirectional(E,nodeCount,start(1),start(2),notify);result.diagnostics.nodes=ids;
if isempty(ids),result.status.code='no_interval_path';return;end
result=roadPath(result,c,q0,G,P,M,E,ids,k);

 function retain(route,edges)
  cp.Budget('check');
  saved=roadPath(result,c,q0,G,P,M,E,route,edges);
  best=cp.Incumbent('get');
  if isempty(best)||saved.solver.native_cost<best.solver.native_cost
   cp.Incumbent('set',saved);cp.Budget('first');
  end
 end
end

function result=roadPath(result,c,q0,G,P,M,E,ids,k)
result.diagnostics.nodes=ids;
line=ceil(ids(:)/M);u=(mod(ids(:)-1,M)+.5)/M;Q=roadAt(G(line,:),u);
arcs=[];
for j=1:numel(k)
 [ds,kap]=roadPair(Q(j,:),Q(j+1,:),E(k(j),4),P.samples);
 arcs=[arcs;ds(:) kap(:)]; %#ok<AGROW>
end
result.diagnostics.transitionTypes=E(k,4);result.diagnostics.boundCost=sum(E(k,3));
result.diagnostics.junctions=Q;cfg=BenchmarkConfig();
result.path=cp.PathFromArcs(q0,arcs,c.vehicle,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','solved','message','Found a path using numerically screened roadmap intervals.');
result.solver.success=true;result.solver.native_cost=result.diagnostics.boundCost;
end

function G=roadGuides(q0,qf,P)
% Fixed geometric layout of guide segments in the two approach frames.
% It specifies orientations and locations, not paths or required visits.
% Every segment is connected to every other, both travel directions allowed.
G=[q0 0;qf 0];
for q=[q0;qf]'
 a=q(3);R=[cos(a) sin(a);-sin(a) cos(a)];
 X=[P.longitudinal(:) zeros(numel(P.longitudinal),2)];
 for r=P.radius
  for s=[-1 1],for lateral=[-1 1]
   angle=deg2rad(P.steerGrid(:));theta=angle*s*lateral;
   foot=[s*r*sin(angle),lateral*r*(1-cos(angle))];
   for d=P.tangentOffset
    X=[X;foot+s*d*[cos(theta),sin(theta)],theta]; %#ok<AGROW>
   end
  end,end
 end
 G=[G;X(:,1:2)*R+q(1:2)',a+X(:,3),ones(size(X,1),1)*P.rho]; %#ok<AGROW>
end
% Additional straight bays and oblique aisle headings in the stall frame.
% These are short, unorchestrated guide segments with no required order.
[u,v,w]=ndgrid([2.6 3.40 4.2 5.0 5.8 6.6 7.4 8.3],[-3.8 -2.6 -1.4 -.45 0 .45 1.4 2.6 3.8],[-60 -35 -17 0 17 35 60]);
X=[u(:) v(:) deg2rad(w(:))];
a=qf(3);R=[cos(a) sin(a);-sin(a) cos(a)];
G=[G;X(:,1:2)*R+qf(1:2),a+X(:,3),ones(size(X,1),1)*P.rho];
end

function Q=roadAt(G,x)
Q=G(:,1:3);Q(:,1:2)=Q(:,1:2)+(x-.5).*G(:,4).*[cos(G(:,3)) sin(G(:,3))];
end

function [valid,maybe,len]=roadIntervals(G,R,mode,v,g,P)
% Evaluate extreme points and local margins in physical distance units.
% Lipschitz estimates here are numerical bounds, not formal certificates.
n=size(R,1);minE=inf(n,1);maxE=-inf(n,1);len=zeros(n,1);
diam=R(:,5).*hypot(G(R(:,1),4),G(R(:,2),4));
for a=0:1,for b=0:1
 A=roadAt(G(R(:,1),:),R(:,3)+a*R(:,5));B=roadAt(G(R(:,2),:),R(:,4)+b*R(:,5));
 [~,~,p,d,phi]=roadPair(A,B,mode,P.samples,true);
 % Express angular, length, curvature and separation errors in metres.
 % A biarc of chord c needs c>=2*sin(phi)/kmax. For triangular
 % curvature, the required length is 4*abs(phi)/kmax (see Sec II-C).
 f=abs(phi);k=v.kappa_max*P.curvatureFraction;
 if mode==1,ex=max(2*sin(min(f,pi/2))/k-p,[],2);
 else,ex=max(4*f/k-p./max(.01,roadRatio(phi,P.samples)),[],2);end
 e=max([P.minChord-d,(max(f,[],2)-P.maxPhi).*d,ex],[],2);
 % A failed corner suffices to rule out a certified cell. Only potentially
 % usable transitions need the costlier sampled rectangle/obstacle test.
 use=find(e<=diam*2);
 for first=1:600:numel(use)
  z=use(first:min(first+599,end));[ds,kap]=roadPair(A(z,:),B(z,:),mode,P.samples);
  len(z)=max(len(z),sum(abs(ds),2));
  dyaw=ds.*kap;Y=A(z,3)+cumsum(dyaw,2)-.5*dyaw;
  step=ds.*sinc(dyaw/(2*pi));X=A(z,1)+cumsum(step.*cos(Y),2);Yp=A(z,2)+cumsum(step.*sin(Y),2);
  Y=Y+.5*dyaw;dist=roadClear([X(:) Yp(:) Y(:)],g);
  e(z)=max(e(z),P.separation-min(reshape(dist,size(ds)),[],2));
 end
 minE=min(minE,e);maxE=max(maxE,e);
end,end
valid=maxE+diam*.6<0;maybe=~valid & minE-diam*.6<=0;
end

function [ds,kap,c,d,phi]=roadPair(a,b,mode,n,only)
% Symmetric join from Fig. 1. Reverse the traversal axis by pi in reverse.
dxy=b(:,1:2)-a(:,1:2);d=hypot(dxy(:,1),dxy(:,2));ang=atan2(dxy(:,2),dxy(:,1));
s=sign(cos(a(:,3)-ang)+cos(b(:,3)-ang));s(s==0)=1;ang=ang+(s<0)*pi;
u=wrap(a(:,3)-ang);w=wrap(b(:,3)-ang);
c=d./max(1e-8,2*cos((u-w)/4));phi=[(3*u+w)/4 (u+3*w)/4];ds=[];kap=[];
if nargin==5 && only,return;end
if mode==1
 lengths=c./sinc(phi/pi);shape=ones(1,n);
else
 lengths=c./roadRatio(phi,n);z=((1:n)-.5)/n;shape=4*min(z,1-z);
end
yaw=[-2 2].*phi;ds=repelem(lengths.*s/n,1,n);
kap=[s.*yaw(:,1)./lengths(:,1).*shape s.*yaw(:,2)./lengths(:,2).*shape];
end
function w=wrap(x)
w=atan2(sin(x),cos(x));
end
function u=roadRatio(phi,n)
% Midpoint representation of two linear-curvature ramps. Equal-length
% circular subarcs are rescaled to close each half-chord exactly.
z=((1:n)-.5)/n;shape=4*min(z,1-z);du=2*shape/n;h=cumsum(du)-1-du*.5;
u=zeros(size(phi));
for i=1:n,u=u+cos(phi*h(i)).*sinc(phi*du(i)/(2*pi))/n;end
end

function val=roadClear(q,g)
% Signed separating-axis margin. Positive is clear. One row per sample.
v=g.vehicle;ct=cos(q(:,3));st=sin(q(:,3));l=v.length/2;w=v.lb/2;
cx=q(:,1)+(l-v.lr)*ct;cy=q(:,2)+(l-v.lr)*st;
val=inf(size(ct));
for i=1:numel(g.polygons)
 ob=g.polygons{i};h=-inf(size(ct));
 for j=1:size(ob.axes,1)
  a=ob.axes(j,1);b=ob.axes(j,2);r=l*abs(ct*a+st*b)+w*abs(ct*b-st*a);
  m=cx*a+cy*b;h=max(h,max(ob.lo(j)-m-r,m-r-ob.hi(j)));
 end
 for j=1:2
  if j==1,a=ct;b=st;r=l;else,a=-st;b=ct;r=w;end
  p=ob.p;proj=a.*p(:,1)'+b.*p(:,2)';mid=a.*cx+b.*cy;
  h=max(h,max(min(proj,[],2)-mid-r,mid-r-max(proj,[],2)));
 end
 val=min(val,h);
end
end

function [ids,rows]=roadBidirectional(E,n,a,b,notify)
G=sparse([E(:,1);E(:,2)],[E(:,2);E(:,1)],repmat((1:size(E,1))',2,1),n,n);
d=inf(n,2);d(a,1)=0;d(b,2)=0;done=false(n,2);pred=zeros(n,2);
best=inf;meet=0;ids=[];rows=[];
while true
 f=d;f(done)=inf;[m,j]=min(f,[],1);if sum(m)>=best,break;end
 [~,side]=min(m);p=j(side);done(p,side)=true;[u,~,k]=find(G(:,p));
 z=d(p,side)+E(k,3);improve=z<d(u,side);d(u(improve),side)=z(improve);pred(u(improve),side)=p;
 [candidate,i]=min(sum(d,2));
 if candidate<best
  best=candidate;meet=i;
  if ~isempty(notify)
   [path,edges]=roadRoute(G,pred,a,b,meet);
   notify(path,edges);
  end
 end
end
if meet==0,return;end
[ids,rows]=roadRoute(G,pred,a,b,meet);
end

function [ids,rows]=roadRoute(G,pred,a,b,meet)
ids=meet;
while ids(1)~=a,ids=[pred(ids(1),1) ids];end %#ok<AGROW>
while ids(end)~=b,ids=[ids pred(ids(end),2)];end %#ok<AGROW>
rows=full(G(sub2ind(size(G),ids(1:end-1),ids(2:end))));
end

