function result=Plan_SlotLoop(c)
% Zhang et al. T-ITS (2026) Eqs 5-6,16-27. Static metric map.
% Memory is built solely in a slot frame, before reading task geometry.
c=cp.PlanningCase(c);v=c.vehicle;cfg=BenchmarkConfig();
pr=struct('ratio',.81,'step',.42,'clearance',.133,'cell',.15,'yaw',pi/45, ...
 'period',3,'greedy',1.22,'maxExpand',11500,'samples',3,'switchCost',1.25, ...
 'steerCost',1.25,'spacing',.03,'parallelSpan',2.3,'normalSpan',1.75);
kmax=v.kappa_max*pr.ratio;db=slotLibrary(kmax);
result=cp.EmptyResult('SlotLoop',c.id,'path');t=c.task;q0=[t.x0 t.y0 t.theta0];
[P,Q,parallel]=slSlot(c); % marked slot and entrance ordering, metric map
origin=[v.length/2-v.lr 0];Q=Q+origin;[R,b,res]=registerSlot(Q,P);
yaw=atan2(R(1,2),R(1,1));G=hacg.Geometry(c);G=rmfield(G,'canonical');
% Match slot in map coordinates and reject incompatible database entries.
if ~G.free(q0,pr.clearance),result.status.code='initial_margin';return;end
d=struct('settings',pr,'databaseCount',numel(db),'landmarks',P,'template',Q,...
 'rotation',R,'translation',b,'fitRMSE',res,'parallel',parallel,'tested',0);
result.diagnostics=d;
if norm(b-[t.xf t.yf])>1e-6||abs(atan2(sin(yaw-t.thetaf),cos(yaw-t.thetaf)))>1e-6
 result.status.code='slot_registration';return
end
normal=mean(P(1:2,:))-mean(P);normal=normal/norm(normal);
best=inf;which=0;valid=0;
for j=1:numel(db)
 a=db{j};len=sum(abs(a(:,1)));
 if parallel && ~any(a(:,2)),continue;end
 if ~parallel && any(a(:,2)),continue;end
 z=parking.SamplePrimitives([0 0 0],a,pr.spacing);z=[z(:,1:2)*R+b,z(:,3)+yaw];
 if dot(z(end,1:2)-b,normal)<-1e-7, continue;end
 if ~G.free(z,pr.clearance),continue;end
 valid=valid+1;limit=pr.parallelSpan;if ~parallel,limit=pr.normalSpan;end
 % Rank by entry proximity to the approaching vehicle, with a preferred
 % insertion length. All prototypes have their own measured rigid transform.
 cost=abs(len-limit)+.2*hacg.ReedsSheppDistance(q0,z(end,:),kmax);
 if cost<best,best=cost;which=j;join=z(end,:);tail=flipud(a).*[-1 1];end
end
d.tested=valid;result.diagnostics=d;
if which==0,result.status.code='no_compatible_entry';return;end
% Use the matched entry as the search target. All map computation is timed.
d.entryID=which;d.entry=join;d.insertion=tail;
c.task.xf=join(1);c.task.yf=join(2);c.task.thetaf=join(3);
c.vehicle.kappa_max=kmax;c.vehicle.turning_radius_min=1/kmax;
op=struct('xyResolution',pr.cell,'thetaResolution',pr.yaw,'step',pr.step, ...
 'collisionStep',pr.spacing,'heuristicWeight',pr.greedy,'clearance',pr.clearance,...
 'switchPenalty',pr.switchCost,'reversePenalty',.05,'maxExpanded',pr.maxExpand,...
 'variableStep',false,'analyticEvery',pr.period,'steeringSamples',pr.samples,...
 'nonholonomicHeuristic',true,'steeringChangePenalty',pr.steerCost,'maxSeconds',94);
h=parking.SearchHybridAStar(c,op,G);d.expanded=h.expanded;result.diagnostics=d;
if ~h.success,result.status.code='entry_search_exhausted';return;end
joined=[h.primitives;tail];z=parking.SamplePrimitives(q0,joined,pr.spacing);
if ~G.free(z,pr.clearance),result.status.code='unsafe_join';return;end
result.path=cp.PathFromArcs(q0,joined,v,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','retrieved','message','Approach to registered slot entry with retrieved insertion.');
result.solver.success=true;result.diagnostics.approach=h.primitives;
end
function db=slotLibrary(k)
% Deterministic reference entries. Stored backwards from the parked frame.
db={};
for gear=[1 -1]
 for len=.25:.25:4.5,db{end+1}=[gear*len 0];end
 for turn=[1 -1]
  for factor=[1 .65]
   for len=.25:.25:3.75
    seg=[gear*len turn*k*factor];db{end+1}=seg;
    for back=[.5 1 1.5 2]
     db{end+1}=[seg;-gear*back -turn*k*factor];
    end
   end
  end
 end
end
end
function [R,b,rmse]=registerSlot(Q,P)
% Door edge is known. The semantic correspondences initialize rigid ICP.
c=mean(Q);d=mean(P);[U,~,V]=svd((Q-c)'*(P-d));R=U*diag([1,sign(det(U*V'))])*V';b=d-c*R;
for it=1:10
 A=Q*R+b;cost=sum((reshape(A,4,1,2)-reshape(P,1,4,2)).^2,3);
 [~,idx]=min(cost,[],2);if numel(unique(idx))<4,break;end
 B=P(idx,:);[U,~,V]=svd((A-mean(A))'*(B-mean(B)));D=U*diag([1,sign(det(U*V'))])*V';
 t=mean(B)-mean(A)*D;R=R*D;b=b*D+t;
 if norm(A-Q*R-b,'fro')<1e-10,break;end
end
rmse=sqrt(mean(sum((Q*R+b-P).^2,2)));
end
