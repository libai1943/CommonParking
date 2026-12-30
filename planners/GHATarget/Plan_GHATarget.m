function result=Plan_GHATarget(c)
cp.LiveStage('begin','search');
% Li et al. (2023), Sec. IV, reversed GHA, PMP and sign-conditioned NLP.
% No shared search path, solution bank, or case-specific precomputation.
c=cp.PlanningCase(c);t=c.task;v=c.vehicle;g=hacg.PrepareGeometry(c);
result=cp.EmptyResult('GHATarget',c.id,'trajectory');
op=struct('gamma',.935,'steeringFraction',.93,'searchClearance',.096,'step',.32, ...
 'xy',.1472,'headings',90,'count',200,'cusp',.6,'longBack',9.0,'change',2.0,'turn',.15, ...
 'shortPenalty',10,'searchTime',22,'levels',1,'stride',20,'expanded',950000,'extent',11, ...
 'weights',[1 .025 20 1],'beta',1.60,'nodes',400,'corridorStep',.02,'corridorExtent',3.0, ...
 'clearance',0,'maxIterations',1100,'maxCpuSeconds',90,'maxTime',85);
a=[t.x0 t.y0 t.theta0];b=[t.xf t.yf t.thetaf];pad=op.searchClearance;
k=tan(v.phimax*op.steeringFraction)/v.lw;kr=tan(v.phimax*op.steeringFraction*op.gamma)/v.lw;
p=[v.lw+v.lf+pad,v.lr+pad,v.lb/2+pad,k,kr,op.step,op.xy,op.headings,op.count,op.cusp,op.longBack,op.change,op.turn,op.shortPenalty,op.searchTime,op.levels,op.stride,op.expanded,op.extent,op.weights(4)];
result.diagnostics.settings=op;
if ~hacg.FootprintFree([a;b],g,pad),result.status.code='endpoint';return;end
obs=cellfun(@(x)x.p,g.polygons,'UniformOutput',false);
[paths,stats]=gha_mex(a,b,obs,p);
result.diagnostics.search=stats;result.solver.search_success=~isempty(paths);
cp.LiveStage('finish','search',struct('stats',stats,'count',numel(paths)));
if isempty(paths),result.status.code='no_connection';return;end
% Sec. IV-B2. Piecewise exact bang/coast/brake longitudinal timing
% from the common primitive clock. Every cusp is at rest.
terms=inf(numel(paths),4);seeds=cell(numel(paths),1);
for j=1:numel(paths)
 P=paths{j};raw=struct('success',true,'primitives',P);
 z=cp.OptimizationSeed(c,raw,op.nodes);
 endpoint=norm([z.x(end)-t.xf z.y(end)-t.yf atan2(sin(z.theta(end)-t.thetaf),cos(z.theta(end)-t.thetaf))]);
 if endpoint>1.e-6,continue;end
 seeds{j}=z;sg=sign(P(:,1));runs=cumsum([1;diff(sg)~=0]);signed=accumarray(runs,P(:,1));
 terms(j,:)=[z.t(end),sum(z.a.^2+z.v.^2.*z.omega.^2),numel(signed)-1,sum(max(-signed-op.longBack,0).^2)];
end
[merit,id]=min(terms*op.weights');result.diagnostics.stage1=struct('index',id,'terms',terms,'merit',merit);
if ~isfinite(merit),result.status.code='geometry';return;end
z=seeds{id};result.diagnostics.arcs=paths{id};result.diagnostics.seed=z;
% Sec. IV-C, Eq. (11)-(14), one targeted NLP, explicit Euler at 400 nodes.
discs=cp.CoveringDiscs(v,4,2);[boxes,info]=stc.DiscCorridors(c,z,discs,op);
result.diagnostics.corridors=info;
if ~info.success,result.status.code='corridor';return;end
op=cp.ApplyBudget(op);[trajectory,solver]=SolveTarget(c,z,boxes,discs,op);
result.solver=solver;result.solver.search_success=true;
if ~isempty(trajectory),result.trajectory=trajectory;end
if solver.success
 result.status=struct('success',true,'code','solved','message',solver.message);
else
 result.status.code='optimization_failed';result.status.message=solver.message;
end
end
