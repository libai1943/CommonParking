function result=Plan_HuaTunnel(c)
% Hua et al. T-ITS (2024). Sec III C-D, Algorithms 2 and 3.
% Only the tunnel and soft OCP stages. CommonParking supplies the coarse path.
cp.Budget('check');
result=cp.EmptyResult('HuaTunnel',c.id,'trajectory');
o=struct('nodes',400,'step',.01,'extent',3,'maxTime',80,'energyWeight',.1,'penaltyWeight',1e8,...
 'outerIterations',3,'tol',1e-5,'maxIterations',900,'maxWallSeconds',78,'maxCpuSeconds',72,'objectiveScaling',1);
v=c.vehicle;discs=cp.CoveringDiscs(v,4,2);pol=parking.PolygonData(c);
o.search=struct('xyResolution',.2,'thetaResolution',.2,'step',.5, ...
 'steeringSamples',5,'heuristicWeight',1.5,'reversePenalty',.1,'clearance',0, ...
 'switchPenalty',1.5,'maxExpanded',40000,'maxSeconds',40,'variableStep',false,'collisionStep',.02);
result.diagnostics.options=o;raw=cp.InitialSearch(c,o.search);
result.diagnostics.search=raw;
if ~raw.success,result.status.code='shared_seed_failed';return;end
q=cp.OptimizationSeed(c,raw,o.nodes);q.a([1 end])=0;q.omega([1 end])=0;
result.diagnostics.initial=q;
d=discs.offsets;n=numel(q.x);
X=q.x+cos(q.theta)*d(:,1)'-sin(q.theta)*d(:,2)';
Y=q.y+sin(q.theta)*d(:,1)'+cos(q.theta)*d(:,2)';
P=[X(:) Y(:)];gap=cp.BoxObstacleDistance(P(:,[1 1 2 2]),pol)-discs.radius;
active=gap>0;r=zeros(size(gap));angles=(4:-1:-3)'*pi/4;
dirs=[cos(angles) sin(angles)];
% Minimum over all eight rays. Once any ray is blocked, that radius is final.
for k=1:floor(o.extent/o.step)
 idx=find(active);if isempty(idx),break;end
 probe=repmat(P(idx,:),8,1)+k*o.step*kron(dirs,ones(numel(idx),1));
 ok=reshape(cp.BoxObstacleDistance(probe(:,[1 1 2 2]),pol)>discs.radius,[],8);
 active(idx(~all(ok,2)))=false;r(active)=k*o.step;
end
R=reshape(r,size(X));tunnel=cat(3,X,Y,R);
result.diagnostics.tunnel=struct('centres_and_radii',tunnel,'seed_clearance',reshape(gap,size(X)), ...
 'occluded_seeds',nnz(gap<=0),'occluded_nodes',nnz(any(reshape(gap<=0,size(X)),2)),'zero_radii',nnz(R==0));
% A blocked disc seed has zero radius as in Algorithm 2. Such cells convey
% no clearance guarantee. Require the exact full-polygon test on the result.
for k=1:o.outerIterations
 cp.Budget('check');
 [z,sol]=HuaSolve(c,q,tunnel,discs,o);
 result.diagnostics.round(k)=struct('penalty',o.penaltyWeight,'solver',sol);result.solver=sol;
 if ~sol.success
  result.status.code='nlp_failed';result.status.message=sol.message;return
 end
 if sol.infeasibility<o.tol
  [safe,clearance]=parking.FootprintClearance([z.x,z.y,z.theta],c,0);
  result.solver.minimum_gap=min(clearance);
  if ~safe,result.status.code='native_polygon_check_failed';return;end
  result.trajectory=rmfield(z,{'cx','cy'});
  result.status=struct('success',true,'code','solved','message','Soft circular-tunnel NLP solved and full body checked.');
  return
 end
 q=z;
end
result.status.code='infeasibility_limit';
end

