function result=Plan_GuoStrategy(c)
% Guo et al. RAS 2026. Stationary obstacles, one known parking target.
c=cp.PlanningCase(c);t=c.task;g=hacg.PrepareGeometry(c);cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('GuoStrategy',c.id,'path');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];obs=cellfun(@(x)x.p,g.polygons,'UniformOutput',false);
op=struct('ramp',.56,'headingStepDeg',7.5,'lineStep',.48,'maxTurnDeg',120,'rampSamples',40,'radii',3,'clearance',.077);
result.diagnostics.settings=op;pad=op.clearance;
if ~hacg.FootprintFree([q0;qf],g,pad),result.status.code='endpoint';return;end
params=[v.lw+v.lf+pad,v.lr+pad,v.lb/2+pad,v.kappa_max,op.ramp,op.headingStepDeg,op.lineStep,cp.Budget('remaining')-3,op.maxTurnDeg,op.rampSamples,op.radii];
extended=cp.Budget('full');
if extended
 ccp.EnsureNative();
 params(8)=cp.Budget('remaining')-cp.Budget('reserve');
 [P,s]=guostrategy_mex(q0,qf,obs,params,@retain);
 saved=cp.Incumbent('get');
 if ~isempty(saved)
  saved.diagnostics.enumeration=statistics(s);
  result=saved;
  return
 end
else
 [P,s]=guostrategy_mex(q0,qf,obs,params);
end
result.diagnostics.search=statistics(s);
if s(13)>0,result.status.code='timeout';return;end
if isempty(P),result.status.code='no_connection';return;end
if extended,result.status.code='no_verified_candidate';return;end
ccp.EnsureNative();
result=makePath(result,c,q0,qf,v,cfg,op,s);
 function retain(layout)
  candidate=makePath(result,c,q0,qf,v,cfg,op,layout);
  if candidate.status.success&&cp.Budget('remaining')>0
   cp.Incumbent('set',candidate);cp.Budget('first');
  end
 end
end

function out=statistics(s)
out=struct('turnCombinations',s(1),'fits',s(2),'screened',s(3),'swept',s(4),'radius',s(5),...
 'strategy',s(6),'pattern',s(7),'parts',s(8),'reversals',s(9),'length',s(10),'criterion',s(11),'searchTime',s(12),'timedOut',s(13),'layout',s(14:end));
end

function result=makePath(result,c,q0,qf,v,cfg,op,s)
% Materialize the native linear curvature law, not its circular search
% quadrature. Correct the two free straight lengths for quadrature error.
t=c.task;result.diagnostics.search=statistics(s);
z=s(14:end);q=[q0 0];u=zeros(0,3);lineIx=[];lineHead=[];head=q0(3);
for j=1:3:numel(z)
 if abs(z(j))>1.e-7
   lineIx(end+1)=size(u,1)+1;lineHead(end+1)=head;u(end+1,:)=[z(j),0,0]; %#ok<AGROW>
 end
 if j>=numel(z),continue;end
 d=z(j+1);turn=z(j+2);head=head+turn;k=1/s(5);
 f=min(1,sqrt(abs(turn)/(k*op.ramp)));L=op.ramp*f;A=max(0,abs(turn)/(k*f)-L);peak=sign(turn)*d*k*f;
 u(end+1,:)=[d*L 0 peak/L]; %#ok<AGROW>
 if A>1.e-9,u(end+1,:)=[d*A peak 0];end %#ok<AGROW>
 u(end+1,:)=[d*L peak -peak/L]; %#ok<AGROW>
end
stop=cc_steer_mex('sample',q,u,sum(abs(u(:,1))));
D=[cos(lineHead);sin(lineHead)];dxy=qf(1:2)-stop(1:2);
du=pinv(D)*dxy(:);
if norm(du,inf)>1e-3||any(sign(u(lineIx,1)+du)~=sign(u(lineIx,1)))
 result.status.code='quadrature';return
end
u(lineIx,1)=u(lineIx,1)+du;
body=[v.lw+v.lf v.lr v.lb/2];ob=parking.PolygonData(c);
cert=struct('margin',.0,'kappa',v.kappa_max,'checkStep',.08,'minimumStep',1.e-6,'clearanceCap',1.);
if ~ccp.Edge(q,u,ob.vertices,body,cert),result.status.code='clearance';return;end
result.diagnostics.quadratureResidual=dxy;
result.diagnostics.linearCorrection=du;
result.diagnostics.actualLength=sum(abs(u(:,1)));
result.diagnostics.actualCriterion=result.diagnostics.actualLength+1.5*s(9)+.08*s(8);
result.path=ccp.Path(q,u,v,cfg.output.path_spacing_max_m);r=result.path;
if norm([r.x(end)-t.xf r.y(end)-t.yf atan2(sin(r.theta(end)-t.thetaf),cos(r.theta(end)-t.thetaf))])>1.e-6
 result.status.code='geometry';return
end
result.status=struct('success',true,'code','solved','message','Found a continuous-curvature parking layout.');
% The native search ranks the quadrature layouts. The corrected criterion
% is retained separately for inspection after exact spiral reconstruction.
result.solver.success=true;result.solver.native_cost=s(11);
end
