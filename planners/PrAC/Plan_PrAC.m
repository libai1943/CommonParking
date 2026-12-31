function result=Plan_PrAC(c)
% Botros & Smith (2023), Sec. V. PrAC with a forward/reverse SE(2) metric.
% The reusable Eq. (7) library contains no test-scene information.
c=cp.PlanningCase(c);t=c.task;g=hacg.PrepareGeometry(c);cfg=BenchmarkConfig();
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf]; result=cp.EmptyResult('PrAC',c.id,'path');
file=fullfile(fileparts(mfilename('fullpath')),'PrAC_library.mat');
S=load(file,'lib');L=S.lib;assert(abs(L.k-L.rate*c.vehicle.kappa_max)<1e-10);
p=struct('lambda',0.6,'clearance',0.126,'ds',.04,'nodes',18000,'expansions',2600);
T=makeGraph(L);
% Uniform rigid coordinate choice. Align the chart with the target pose.
world0=q0;g.origin=qf;u=qf(3);
g.turn=[cos(u) sin(u);-sin(u) cos(u)];
q0=[(q0(1:2)-qf(1:2))*g.turn',q0(3)-u];qf=zeros(1,3);
[U,V,link,meta]=search(q0,qf,T,L,p,g);
result.diagnostics.settings=p;result.diagnostics.search=meta;
result.diagnostics.lattice=rmfield(L,{'actions','cost','endpoints'});
if isempty(U),result.status.code='no_connection';return;end
P=[U;V];result.diagnostics.original_path_vertices=P;
notify=[];
if cp.Budget('full')
 notify=@(chain)retain(c,world0,cfg.output.path_spacing_max_m,chain);
 % The two traces and their checked bridge already reach the task goal.
 notify(vertcat(link{:}));
end
arcs=pruneDAG(P,link,L.k,p,g,notify);result.diagnostics.arc_count=size(arcs,1);
result.path=cp.PathFromArcs(world0,arcs,c.vehicle,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','solved','message','Joined PrAC frontiers and performed deterministic DAG smoothing.');
result.solver.success=true;
if ~isempty(notify),result.solver.native_cost=sum(abs(arcs(:,1)));end
end

function retain(c,start,spacing,arcs)
if isempty(arcs)||~all(isfinite(arcs),'all'),return;end
value=sum(abs(arcs(:,1)));previous=cp.Incumbent('get');
if ~isempty(previous)&&value>=previous.solver.native_cost-1e-9,return;end
candidate=cp.EmptyResult('PrAC',c.id,'path');
candidate.path=cp.PathFromArcs(start,arcs,c.vehicle,spacing);
p=candidate.path;t=c.task;delta=p.theta(end)-t.thetaf;
if max(abs([p.x(end)-t.xf,p.y(end)-t.yf,atan2(sin(delta),cos(delta))]))>1e-6,return;end
candidate.status=struct('success',true,'code','solved','message','Complete checked PrAC route.');
candidate.solver=struct('success',true,'native_cost',value);
cp.Incumbent('set',candidate);cp.Budget('first');
end

function T=makeGraph(L)
% Same reusable control sets in the start tree and reversed edges in the goal tree.
z=struct('vertices',zeros(0,3),'cost',zeros(0,1),'piece',{{}});T=repmat(z,2,L.H);
for h=0:L.H-1
 m=floor(h/L.M);D=round([cos(m*pi/2) sin(m*pi/2);-sin(m*pi/2) cos(m*pi/2)]);
 s=1+mod(h,L.M);v=L.endpoints{s};v=[v(:,1:2)*D*L.grid, mod(v(:,3)+m*L.M,L.H)*L.d];
 T(1,h+1).vertices=v;T(1,h+1).cost=L.cost{s}';T(1,h+1).piece=L.actions{s};
 for i=1:size(v,1)
  j=1+mod(round(v(i,3)/L.d),L.H);
  T(2,j).vertices(end+1,:)=[-v(i,1:2) h*L.d];
  T(2,j).cost(end+1,1)=L.cost{s}(i);T(2,j).piece{end+1}=rev(L.actions{s}{i});
 end
end
end

function [U,V,A,meta]=search(q0,qf,T,L,p,g)
U=[];V=[];A={};meta=struct('expansions',0,'visited',[1 1]);
N=p.nodes;Q=zeros(N,3,2);Q(1,:,1)=q0;Q(1,:,2)=qf;Q(1,3,:)=mod(Q(1,3,:),2*pi);
G=inf(N,2);G(1,:)=0;old=zeros(N,2);pieces=cell(N,2);open=false(N,2);open(1,:)=true;
% Dense indexing over a finite chart centered on the query, +/- 96 cells.
ids=zeros(193,193,L.H,2,'uint32');origin=qf(1:2);center=round((q0(1:2)-origin)/2/L.grid);
a=.5*p.lambda;b=1-a;m=[1 1];
for iter=1:p.expansions
 if cp.Budget('remaining')<5,break;end
 s=1+mod(iter-1,2);r=3-s;
 left=find(open(1:m(s),s));right=find(open(1:m(r),r));
 if isempty(left)||isempty(right),break;end
 % Eq. (9). The maximum of two lower bounds on length is admissible.
 C=Q(right,:,r);D=Q(left,:,s);w=G(right,r)';
 best=inf;u=0;z=0;
 for h=1:192:size(D,1)
  block=h:min(h+191,size(D,1));d=abs(D(block,3)-C(:,3)');d=min(d,2*pi-d);
  [hh,ix]=min(max(sqrt((D(block,1)-C(:,1)').^2+(D(block,2)-C(:,2)').^2),d/L.k)+w,[],2);
  [f,ii]=min(a*G(left(block),s)+b*hh);
  if f<best,best=f;u=left(block(ii));z=right(ix(ii));end
 end
 q=Q(u,:,s);qt=Q(z,:,r);open(u,s)=false;meta.expansions=iter;
 [arc,travel]=bridge(q,qt,L.k);
 if isfinite(travel) && clearArc(q,arc,g,p)
  if s==2,arc=rev(arc);[u,z]=deal(z,u);end
  [U,B]=trace(Q,old,pieces,u,1);[V,C]=trace(Q,old,pieces,z,2);V=flipud(V);
  A=[B {arc} cellfun(@rev,fliplr(C),'UniformOutput',false)];
  if travel<1e-9,V(1,:)=[];A(numel(B)+1)=[];end
  meta.visited=m;return
 end
 hq=1+mod(round(q(3)/L.d),L.H);E=T(s,hq);
 if u==1 && (s==1 || abs(q(3)/L.d-round(q(3)/L.d))>1e-8)
  E=offGrid(q,E,L,origin);
 else
  E.vertices(:,1:2)=E.vertices(:,1:2)+q(1:2);
 end
 for k=1:size(E.vertices,1)
  v=E.vertices(k,:);if ~isfinite(E.cost(k))||E.cost(k)<1e-8,continue;end
  index=round((v(1:2)-origin)/L.grid)-center+97;hh=1+mod(round(v(3)/L.d),L.H);
  if any(index<1|index>193),continue;end
  j=double(ids(index(1),index(2),hh,s));new=G(u,s)+E.cost(k);
  if j>0 && (~open(j,s) || new>=G(j,s)-1e-9),continue;end
  if ~clearArc(q,E.piece{k},g,p),continue;end
  if j==0
   if m(s)>=N,meta.visited=m;return;end
   m(s)=m(s)+1;j=m(s);ids(index(1),index(2),hh,s)=j;
  end
  Q(j,:,s)=v;G(j,s)=new;old(j,s)=u;pieces{j,s}=E.piece{k};open(j,s)=true;
 end
end
meta.visited=m;
end

function E=offGrid(q,E,L,origin)
% Algorithm 1, lines 6-14. Instantiate only the two actual roots, timed.
roundq=L.grid*round((q(1:2)-origin)/L.grid)+origin;
for j=1:size(E.vertices,1)
 w=E.vertices(j,:);w(1:2)=w(1:2)+roundq;
 d=sign(w(1:2)-q(1:2))*L.grid;
 candidates=unique(w+[0 0 0;0 d(2) 0;d(1) 0 0;d 0],'rows','stable');
 E.cost(j)=inf;
 for i=1:size(candidates,1)
  [arc,c]=bridge(q,candidates(i,:),L.k);
  if c<E.cost(j),E.vertices(j,:)=candidates(i,:);E.cost(j)=c;E.piece{j}=arc;end
 end
end
end
function [A,c]=bridge(q,v,k)
if norm(q(1:2)-v(1:2))<1e-9&&abs(sin((q(3)-v(3))/2))<1e-9,A=zeros(0,2);c=0;return;end
[a,b]=hacg.ReedsSheppCandidates(q,v,k);
if isempty(b),A=[];c=inf;return;end
[c,j]=min(b);A=a{j};
end
function a=rev(a)
a=flipud(a);a(:,1)=-a(:,1);
end
function yes=clearArc(q,A,g,p)
world=[q(1:2)*g.turn+g.origin(1:2),q(3)+g.origin(3)];
yes=hacg.FootprintFree(parking.SamplePrimitives(world,A,p.ds),g,p.clearance);
end
function [P,B]=trace(Q,old,pieces,u,s)
v=u;
while old(v(1),s)~=0,v=[old(v(1),s) v];end
P=Q(v,:,s);B=reshape(pieces(v(2:end),s),1,[]);
end
function A=pruneDAG(P,link,k,p,g,notify)
% Algorithm 2; n=0 random samples. Retain the original path edges.
m=size(P,1);dist=inf(m,1);dist(1)=0;from=zeros(m,1);edges=cell(m,1);
for i=1:m-1
 for j=i+1:m
  if j==i+1
   b=link{i};c=sum(abs(b(:,1)));
   if dist(i)+c<dist(j)
    dist(j)=dist(i)+c;from(j)=i;edges{j}=b;
    if j==m&&~isempty(notify),notify(route(m,edges,from));end
   end
  end
  if cp.Budget('remaining')<3.5 || dist(i)+norm(P(i,1:2)-P(j,1:2))>=dist(j)-1e-9,continue;end
  [x,d1]=bridge(P(i,:),P(j,:),k);[y,d2]=bridge(P(j,:),P(i,:),k);B={x rev(y)};
  [cost,order]=sort([d1 d2]);
  for r=1:2
   if dist(i)+cost(r)>=dist(j)-1e-9,break;end
   b=B{order(r)};
   if clearArc(P(i,:),b,g,p)
    dist(j)=dist(i)+cost(r);from(j)=i;edges{j}=b;
    if j==m&&~isempty(notify),notify(route(m,edges,from));end
    break
   end
  end
 end
end
A=route(m,edges,from);
end
function A=route(m,edges,from)
A=zeros(0,2);
while m>1,A=[edges{m};A];m=from(m);end
end

