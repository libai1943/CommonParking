function result=Plan_WadaPPR(c)
% Wada et al., IEEE T-IE 2003. Parking possibility region planning.
c=cp.PlanningCase(c);t=c.task;g=hacg.PrepareGeometry(c);cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('WadaPPR',c.id,'trajectory');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];obs=cellfun(@(x)x.p,g.polygons,'UniformOutput',false);
op=struct('curvatureFraction',.997,'radiusStep',.095,'levels',6,'stroke',.5,'keep',3700,'extra',3,'clearance',.041);
lane=abs(cos(t.theta0-t.thetaf))>=sqrt(.5);
result.diagnostics.settings=op;result.diagnostics.parallelApproach=lane;pad=op.clearance;
if ~hacg.FootprintFree([q0;qf],g,pad),result.status.code='endpoint';return;end
params=[v.lw+v.lf+pad,v.lr+pad,v.lb/2+pad,v.kappa_max*op.curvatureFraction,op.radiusStep,cp.Budget('remaining')-3,op.stroke,op.levels,op.keep,op.extra,double(lane)];
[P,s]=wadappr_mex(q0,qf,obs,params);
result.diagnostics.ppr=struct('tested',s(1),'candidates',s(2),'extraCommands',s(3),'visited',s(4),'angleDegrees',s(5),'radius',s(6),'meanTarget',s(7),'changes',s(8),'length',s(9),'s',s(10),'timeout',s(11),'join',s(12:14));
if s(11)>0,result.status.code='timeout';return;end
if isempty(P),result.status.code='no_connection';return;end
result.diagnostics.primitives=P;
result.path=cp.PathFromArcs(q0,P,v,cfg.output.path_spacing_max_m);r=result.path;
if norm([r.x(end)-t.xf r.y(end)-t.yf atan2(sin(r.theta(end)-t.thetaf),cos(r.theta(end)-t.thetaf))])>1.e-6
 result.status.code='geometry';return
end
[result.trajectory,result.diagnostics.commands]=wadaClock(q0,P,v);
result.status=struct('success',true,'code','solved','message','Reached a parking possibility region and then the bay centreline.');
result.solver.success=true;
end
function [q,commands]=wadaClock(start,P,v)
% Wada et al., III-B and Figs.6-7: no steering changes while moving.
% Each nominal distance command finishes at rest. The driver delay is zero.
a=min(v.a_accel,v.a_brake);rate=v.wmax;dt=.02;
Z=[0 start 0 0];commands=zeros(size(P,1),5);
for j=1:size(P,1)
  s=P(j,1);k=P(j,2);L=abs(s);sg=sign(s);
  phi=atan(v.lw*k);d=phi-Z(end,6);wait=abs(d)/rate;
  commands(j,1)=size(Z,1);
  if wait>1.e-9
    t=linspace(0,wait,ceil(wait/dt)+1)';t=t(2:end);
    Z=[Z;Z(end,1)+t repmat(Z(end,2:4),numel(t),1) zeros(size(t)) Z(end,6)+(t/wait)*d];
  end
  commands(j,2)=size(Z,1);
  vmax=v.v_forward;if s<0,vmax=v.v_reverse;end
  peak=min(vmax,sqrt(a*L));ta=peak/a;tc=max(0,(L-peak*ta)/peak);T=2*ta+tc;
  t=linspace(0,ta,ceil(ta/dt)+1)';
  if tc>1e-8,r=linspace(ta,ta+tc,ceil(tc/dt)+1)';t=[t;r(2:end)];end
  r=linspace(ta+tc,T,ceil(ta/dt)+1)';t=[t(2:end);r(2:end)];
  speed=min(peak,a*min(t,T-t));m=peak*(t-ta/2);
  l=t<=ta;m(l)=.5*a*t(l).^2;h=t>=T-ta;m(h)=L-.5*a*(T-t(h)).^2;
  orig=Z(end,2:4);yaw=orig(3)+sg*m*k;
  if k==0
    x=orig(1)+sg*m*cos(orig(3));y=orig(2)+sg*m*sin(orig(3));
  else
    x=orig(1)+(sin(yaw)-sin(orig(3)))/k;y=orig(2)+(cos(orig(3))-cos(yaw))/k;
  end
  Z=[Z;Z(end,1)+t x y yaw sg*speed repmat(phi,numel(t),1)];
  commands(j,3:5)=[size(Z,1) wait T];
end
t=Z(:,1);u=Z(:,5);phi=Z(:,6);
q=struct('t',t,'x',Z(:,2),'y',Z(:,3),'theta',Z(:,4),'v',u,'phi',phi,'a',[diff(u)./diff(t);0],'omega',[diff(phi)./diff(t);0]);
assert(all(diff(t)>0)&&max(abs(q.a))<=a+1.e-7&&max(abs(q.omega))<=rate+1.e-7);
end
