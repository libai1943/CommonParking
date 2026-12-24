function result=Plan_LianEHA(c)
% J. Lian et al., IEEE T-IV (2023), doi:10.1109/TIV.2023.3268088.
% A* passage classification, enhanced hybrid A* search, two-stage corridors,
% penalized OCP. No local speed zones are specified by the twelve tasks.
cp.Budget('check');
result=cp.EmptyResult('LianEHA',c.id,'trajectory');
o=struct('nodes',400,'grid',.2,'passageWidth',4.5,'boundarySpacing',30, ...
    'step1',.2,'step2',.02,'extent',4,'nudgeStep',.01,'nudgeLimit',1.0, ...
    'maxTime',60,'energyWeight',.01,'penaltyWeight',1e6,'maximumPenalty',1e9, ...
    'outerIterations',10,'growth',5,'tol',1e-5,'maxIterations',750,'maxWallSeconds',35, ...
    'maxCpuSeconds',30,'objectiveScaling',1);
v=c.vehicle;t=c.task;discs=cp.CoveringDiscs(v,4,2);pol=parking.PolygonData(c);
source=[t.x0 t.y0 t.theta0];target=[t.xf t.yf t.thetaf];result.diagnostics.options=o;
[coarse,g]=LianGrid(c,source(1:2),target(1:2),o.grid,discs.radius);
result.diagnostics.astar=g;
if isempty(coarse),result.status.code='coarse_astar_failed';return;end
boxes=expandBoxes(coarse,discs.radius,pol,o);
n=size(coarse,1);minside=min(boxes(:,2)-boxes(:,1),boxes(:,4)-boxes(:,3));
wide=minside>=o.passageWidth;
cuts=find(diff(wide)~=0);
nodes=source;last=1;marks=[];
for k=cuts(:)'
 if k-last<o.boundarySpacing||n-k<o.boundarySpacing,continue;end
 d=coarse(k,:)-coarse(k-1,:);angle=atan2(d(2),d(1));
 pose=[coarse(k,:) angle];
 if ~parking.FootprintClearance(pose,c,0),continue;end
 nodes(end+1,:)=pose;last=k;marks(end+1)=k;
end
nodes(end+1,:)=target;
result.diagnostics.coarse=struct('xy',coarse,'box',boxes,'width',minside,'wide',wide,'boundaries',cuts,'selected',marks,'nodes',nodes);
o.search=struct('xyResolution',o.grid,'thetaResolution',.2,'step',.5, ...
 'steeringSamples',5,'heuristicWeight',1.5,'reversePenalty',.1,'clearance',0, ...
 'switchPenalty',1.5,'maxExpanded',40000,'maxSeconds',40,'variableStep',false,'collisionStep',.02);
if size(nodes,1)==2
 % No intermediate boundary after Eq. (18), so the only subproblem is
 % the benchmark start/goal pair. Charge the exact common search time.
 raw=cp.InitialSearch(c,o.search);
else
 % Every intermediate subproblem is actually searched and timed here.
 raw=struct('success',true,'primitives',zeros(0,2),'shared_initialization',false);
 for k=1:size(nodes,1)-1
  cc=c;cc.task=struct('x0',nodes(k,1),'y0',nodes(k,2),'theta0',nodes(k,3), ...
   'xf',nodes(k+1,1),'yf',nodes(k+1,2),'thetaf',nodes(k+1,3));
  l=parking.SearchHybridAStar(cc,o.search,hacg.Geometry(cc));raw.leg(k)=l;
  if ~l.success,raw.success=false;break;end
  raw.primitives=[raw.primitives;l.primitives];
 end
end
result.diagnostics.search=raw;
if ~raw.success,result.status.code='segment_search_failed';return;end
q=cp.OptimizationSeed(c,raw,o.nodes);q.a([1 end])=0;q.omega([1 end])=0;
result.diagnostics.initial=q;
for k=1:o.outerIterations
 cp.Budget('check');
 [corr,nudge]=discCorridor(q,discs,pol,o);
 if isempty(corr),result.status.code='blocked_disc_seed';return;end
 [z,sol]=LianSolve(c,q,corr,discs,o);
 result.diagnostics.round(k)=struct('penalty',o.penaltyWeight,'nudge',nudge,'solver',sol);
 result.solver=sol;
 if ~sol.success
  result.status.code='nlp_failed';result.status.message=sol.message;return
 end
 if sol.infeasibility<o.tol
  [safe,clearance]=parking.FootprintClearance([z.x,z.y,z.theta],c,0);
  result.solver.minimum_gap=min(clearance);
  if ~safe,result.status.code='native_polygon_check_failed';return;end
  result.trajectory=rmfield(z,{'cx','cy'});
  result.status=struct('success',true,'code','solved','message','IPOPT converged inside the two-stage corridors.');
  return
 end
 q=z;o.penaltyWeight=min(o.penaltyWeight*o.growth,o.maximumPenalty);
end
result.status.code='infeasibility_limit';
end

function [boxes,info]=discCorridor(q,discs,pol,o)
d=discs.offsets;n=numel(q.x);
x=q.x+cos(q.theta)*d(:,1)'-sin(q.theta)*d(:,2)';
y=q.y+sin(q.theta)*d(:,1)'+cos(q.theta)*d(:,2)';
P=[x(:),y(:)];original=P;threshold=discs.radius;
valid=cp.BoxObstacleDistance(P(:,[1 1 2 2]),pol)>=threshold;
% CommonParking disc-cover placement for an initially intersecting
% circumscribed disc. Only corridor seeds move, never vehicle states.
info=struct('relocated',nnz(~valid),'maximum',0);
for ring=1:ceil(o.nudgeLimit/o.nudgeStep)
 if all(valid),break;end
 for angle=(0:7)*pi/4
  idx=find(~valid);if isempty(idx),break;end
  R=original(idx,:)+ring*o.nudgeStep*[cos(angle) sin(angle)];
  good=cp.BoxObstacleDistance(R(:,[1 1 2 2]),pol)>=threshold;
  P(idx(good),:)=R(good,:);valid(idx(good))=true;
 end
end
info.maximum=max(vecnorm(P-original,2,2));
if ~all(valid),boxes=[];return;end
boxes=reshape(expandBoxes(P,threshold,pol,o),[n discs.count 4]);
end

function flat=expandBoxes(P,r,poly,o)
% Large expansion steps first, then refine the same boxes using small steps.
flat=P(:,[1 1 2 2]);lengths=zeros(size(flat));
for step=[o.step1 o.step2]
 active=lengths+step<=o.extent+1e-9;
 for sweep=1:ceil(o.extent/step)
  if ~any(active,'all'),break;end
  for side=[4 1 3 2]
   idx=find(active(:,side));if isempty(idx),continue;end
   trial=flat(idx,:);delta=step;if side==1||side==3,delta=-step;end
   trial(:,side)=trial(:,side)+delta;
   free=cp.BoxObstacleDistance(trial,poly)>=r;
   active(idx(~free),side)=false;ok=idx(free);flat(ok,:)=trial(free,:);
   lengths(ok,side)=lengths(ok,side)+step;
   active(lengths(:,side)+step>o.extent+1e-9,side)=false;
  end
 end
end
end


