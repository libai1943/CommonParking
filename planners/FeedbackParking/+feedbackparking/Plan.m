function result = Plan(c,o,g)
% Independently written Lin-Zhu four-phase feedback-simulation adaptation.
% No search planner, numerical optimizer, or fallback is invoked.
cp.Budget('check');
timer=tic;if nargin<2,o=feedbackparking.Config();end
if nargin<3,g=feedbackparking.CommonGeometry(c);end
result=cp.EmptyResult('FeedbackParking',c.id,'path');
result.solver=struct('success',false,'method','LinZhu2018_four_phase', ...
    'source_doi','10.1115/DSCC2018-9195','source_id','A0185');
result.diagnostics=struct('options',o,'geometry',g,'other_planner_fallback',false);
if ~g.applicable,finish('not_applicable',g.reason);return;end
g.corner_radius=o.cornerRadiusHalfWidth*c.vehicle.lb/2;
lc=c;
for j=1:c.obstacle.num_obs
    ob=c.obstacle.obs{j};p=([ob.x(:),ob.y(:)]-g.origin)*g.T';
    lc.obstacle.obs{j}.x=p(:,1)';lc.obstacle.obs{j}.y=p(:,2)';
end
a=localPose([c.task.x0,c.task.y0,c.task.theta0],g);
b=localPose([c.task.xf,c.task.yf,c.task.thetaf],g);
[safe,gap]=parking.FootprintClearance([a;b],lc,o.clearance);
result.diagnostics.endpoint_gap=gap;
if ~safe,finish('endpoint_collision','A required endpoint violates full-body clearance.');return;end
% Phase 1: virtual parked-car retrieval (source Eq.10).
one=feedbackparking.Trace(b,0,g.initial_exit_direction,'los',lc,g,o);
result.diagnostics.phase1=small(one);
if ~one.success,finish(['retrieval_',one.code],'The source LOS retrieval did not reach its ready position.');return;end
% Phases 2 and 3: simulated line attraction (source Eq.5 and Eq.8).
two=feedbackparking.Trace(one.q(end,:),0,one.gear(end),'line',lc,g,o);
three=feedbackparking.Trace(a,0,g.initial_start_direction,'line',lc,g,o);
result.diagnostics.phase2=small(two);result.diagnostics.phase3=small(three);
if ~two.success,finish(['goal_line_',two.code],'The retrieved virtual car did not reach the aisle line.');return;end
if ~three.success,finish(['start_line_',three.code],'The initial virtual car did not reach the aisle line.');return;end
% Phase 4: unique quintic meeting the two line-arrival boundary conditions.
con=feedbackparking.Connect(three.q(end,:),three.kappa(end),two.q(end,:),two.kappa(end),lc,g,o);
result.diagnostics.connection=rmfield(con,{'q','kappa','gear','ds'});
if ~con.success,finish(con.code,'The sole quintic connection failed native checks.');return;end
outQ=[one.q;two.q(2:end,:)];outK=[one.kappa;two.kappa(2:end)];
outGear=[one.gear;two.gear];outDs=[one.ds;two.ds];
q=[three.q;con.q(2:end,:);flipud(outQ(1:end-1,:))];
kap=[three.kappa;con.kappa(2:end);flipud(outK(1:end-1))];
gear=[three.gear;con.gear;-flipud(outGear)];ds=[three.ds;con.ds;flipud(outDs)];
worldXY=q(:,1:2)*g.T+g.origin;
h=[cos(q(:,3)),sin(q(:,3))]*g.T;heading=unwrap(atan2(h(:,2),h(:,1)));
heading=heading+2*pi*round((c.task.theta0-heading(1))/(2*pi));
world=[worldXY,heading];kap=det(g.T)*kap;
[safe,gap]=parking.FootprintClearance(world,c,o.clearance);
if ~safe,finish('final_collision','Final common full-body sampling found a collision.');return;end
cusps=[1;find(diff(gear)~=0)+1;size(world,1)];
result.path=struct('s',[0;cumsum(ds)],'x',world(:,1),'y',world(:,2), ...
    'theta',world(:,3),'phi',atan(c.vehicle.lw*kap),'gear',gear,'cusp_indices',cusps);
err=world(end,:)-[c.task.xf,c.task.yf,c.task.thetaf];err(3)=atan2(sin(err(3)),cos(err(3)));
result.diagnostics.native_endpoint_error=err;
result.diagnostics.minimum_sample_gap=min(gap);
result.diagnostics.collision_check='Full rectangular footprint at rollout midpoint/end and dense connector nodes; not a continuous-time proof.';
result.diagnostics.source_formula_note='Connection second derivative uses -kappa/sin(psi)^3, the Eq.4-consistent correction to the positive sign printed on PDF p.8.';
result.diagnostics.total_switches=nnz(diff(gear));
result.solver.success=true;finish('solved','Four source phases completed with disclosed geometry/numerical adaptation; no fallback.');

    function finish(code,message)
        result.status=struct('success',strcmp(code,'solved'),'code',code,'message',message);
        result.computation_time_s=toc(timer);
    end
end

function q=localPose(q,g)
p=(q(1:2)-g.origin)*g.T';h=g.T*[cos(q(3));sin(q(3))];q=[p,atan2(h(2),h(1))];
end

function d=small(t)
d=rmfield(t,{'q','kappa','gear','ds'});
d.start=t.q(1,:);d.last=t.q(end,:);d.samples=size(t.q,1);
end
