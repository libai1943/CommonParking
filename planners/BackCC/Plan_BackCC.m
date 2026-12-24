function result=Plan_BackCC(c)
% Mueller, Deutscher and Grodde, TCST 2007, IV-C and IV-D.
% A collision-free sequence is the explicit input to the second stage.
result=cp.EmptyResult('BackCC',c.id,'path');ccp.EnsureNative();
v=c.vehicle;ob=parking.PolygonData(c);body=[v.lw+v.lf,v.lr,v.lb/2];t=c.task;
start=[t.x0 t.y0 t.theta0 0];goal=[t.xf t.yf t.thetaf 0];
o=hpocp.Config();raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='no_input_curve';return;end
P=raw.primitives;P=P(abs(P(:,1))>1e-10,:);L=sum(abs(P(:,1)));
p=struct('grid',.20,'K',4,'minv',.06,'nominal',.55,'checkStep',.08,'minimumStep',2e-6,'clearanceCap',.5,'margin',0,'kappa',v.kappa_max,'minSpacing',.01);
result.diagnostics.settings=p;
s=linspace(0,L,ceil(L/p.grid)+1)';poses=[cp.ArcPose(start(1:3),P,s),zeros(size(s))];
poses(1,:)=start;poses(end,:)=goal;active=size(poses,1);parts={};hops=[];calls=0;refines=0;
% From the current target try the direct link, then test the midpoint
% and consecutively later samples. Bisect only if adjacent points fail.
while active>1
 cp.Budget('check');
 [ok,u,cap]=link(1,active);idx=1;
 if ~ok
  idx=max(2,floor((1+active)/2));
  while idx<active
   [ok,u,cap]=link(idx,active);if ok,break;end
   idx=idx+1;
  end
  if ~ok
   if s(active)-s(active-1)<=p.minSpacing
    result.status.code='local_connection_failed';result.diagnostics.attempts=calls;result.diagnostics.hops=hops;return
   end
   mid=.5*(s(active)+s(active-1));x=cp.ArcPose(start(1:3),P,mid);
   poses=[poses(1:active-1,:);x 0;poses(active:end,:)];s=[s(1:active-1);mid;s(active:end)];
   active=active+1;refines=refines+1;continue
  end
 end
 parts=[{u};parts];hops=[s(idx),s(active),cap,sum(abs(u(:,1)));hops];active=idx;
end
U=vertcat(parts{:});U=U(abs(U(:,1))>1e-12,:);pout=ccp.Path(start,U,v,.03);
err=[pout.x(end)-goal(1),pout.y(end)-goal(2),atan2(sin(pout.theta(end)-goal(3)),cos(pout.theta(end)-goal(3)))];
result.diagnostics.hops=hops;result.diagnostics.attempts=calls;result.diagnostics.bisections=refines;
result.diagnostics.endError=err;result.diagnostics.inputArcs=P;
if any(abs(err)>1e-5)||~parking.FootprintClearance([pout.x,pout.y,pout.theta],c)
 result.status.code='join_or_body_check_failed';return;
end
result.path=pout;result.solver.success=true;result.status=struct('success',true,'code','backward_cc_connection','message','All accepted CC-Steer links verified.');
 function [ok,u,cap]=link(i,j)
  a=poses(i,:);b=poses(j,:);calls=calls+1;
  dist=hacg.ReedsSheppDistance(a(1:3),b(1:3),p.kappa);
  sig=v.wmax/v.lw;cap=max(p.minv,min(p.nominal,sig*dist/(2*p.K*p.kappa)));
  [cells,~]=cc_steer_mex('connect',a,b,[p.kappa,sig/cap]);u=cells{1};
  ok=~isempty(u)&&all(isfinite(u),'all')&&ccp.Edge(a,u,ob.vertices,body,p);
 end
end
