function result=Plan_RegionInit(c)
% Li, Zhang & Shao (KBS 2016), Algorithm 1. Six macro intervals,
% 399 equal subintervals for each NLP. Only a final full solve is returned.
cp.Budget('check');
o=triangle.Config();o.eliminateCorners=true;o.nodes=400;o.areaMargin=.028;
result=cp.EmptyResult('RegionInit',c.id,'trajectory');
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='search_failed';result.status.message='Shared initialization failed.';return;end
initial=cp.OptimizationSeed(c,raw,o.nodes);o.region=slotRegion(c);
result.diagnostics=struct('search',raw,'region',o.region);
rec=Inf;stages=cell(1,6);
for k=1:6
    o.cut=1+round(399*k/6);if k==6,o.cut=401;end
    cap=[3 4 5 8 14 55];o.maxCpuSeconds=cap(k);o=cp.ApplyBudget(o);
    [q,s,n]=reg16.Solve(c,initial,o);
    rec0=rec;
    if s.success && q.t(end)<rec
       rec=q.t(end);initial=q;
    end
    stages{k}=struct('options',o,'solver',s,'native',n,'updated',rec<rec0);
    fprintf('case %d stage %d cut %d ok %d best %g\n',c.id,k,o.cut,s.success,rec);
end
result.diagnostics.stages=stages;result.solver=s;result.solver.search_success=true;
if ~isempty(q),result.trajectory=q;end
if s.success,result.status=struct('success',true,'code','solved','message',s.message);
else,result.status.code='optimization_failed';result.status.message=s.message;end
end
function rect=slotRegion(c)
% A goal-aligned, obstacle-free terminal box; no motion is generated here.
g=c.task;u=c.vehicle;A=[cos(g.thetaf) -sin(g.thetaf);sin(g.thetaf) cos(g.thetaf)];
P=parking.PolygonData(c);polys=P.vertices;ax=cell(size(polys));spans=ax;
for j=1:numel(polys)
 p=(polys{j}-[g.xf g.yf])*A;d=p([2:end 1],:)-p;
 v=[eye(2);d(:,2) -d(:,1)];ax{j}=v';t=p*v';spans{j}=[min(t,[],1);max(t,[],1)];
end
rect=[-u.lr u.lw+u.lf -u.lb/2 u.lb/2];
assert(clearBox(rect,ax,spans),'Target vehicle overlaps an obstacle.');
for j=[3 4 1 2]
 lo=0;hi=6;sgn=(-1)^j;
 for n=1:17
   b=rect;mid=(lo+hi)/2;b(j)=b(j)+sgn*mid;
   if clearBox(b,ax,spans),lo=mid;else,hi=mid;end
 end
 rect(j)=rect(j)+sgn*max(0,lo-.002);
end
end
function ok=clearBox(b,A,S)
p=[b(1) b(3);b(1) b(4);b(2) b(4);b(2) b(3)];ok=false;
for j=1:numel(A)
 w=p*A{j};z=S{j};
 if ~any(max(w,[],1)<z(1,:)-1e-8 | min(w,[],1)>z(2,:)+1e-8),return;end
end
ok=true;
end
