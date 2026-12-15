function q=SampledCurvatureTiming(c,p,N)
% Time attachment only: preserve the declared sampled-path interpolation.
% Forward/backward speed-square passes enforce acceleration and exact
% piecewise-linear steering-rate caps. Every gear change is at rest.
v=c.vehicle;phases={};clock=0;cuts=p.cusp_indices;
startPhi=p.phi(1);
if abs(startPhi)>1e-12,phases{end+1}=struct('type','steer','start',0,'duration',abs(startPhi)/v.wmax,'s',0,'from',0,'to',startPhi);clock=abs(startPhi)/v.wmax;end
for j=1:numel(cuts)-1
 ids=cuts(j):cuts(j+1);s0=p.s(ids);s=unique([s0;(s0(1:end-1)+s0(2:end))/2]);
 phi=interp1(p.s,p.phi,s,'linear');ds=diff(s);slope=diff(phi)./ds;
 cap=min(v.vmax,v.wmax./max(abs(slope),1e-12));nodeCap=min([Inf;cap],[cap;Inf]);
 speed=nodeCap;speed([1 end])=0;
 for k=2:numel(s),speed(k)=min(speed(k),sqrt(speed(k-1)^2+2*v.a_accel*ds(k-1)));end
 for k=numel(s)-1:-1:1,speed(k)=min(speed(k),sqrt(speed(k+1)^2+2*v.a_brake*ds(k)));end
 dt=2*ds./(speed(1:end-1)+speed(2:end));assert(all(isfinite(dt))&&all(dt>0));
 phases{end+1}=struct('type','move','start',clock,'duration',sum(dt),'s',s,'v',speed,'times',[0;cumsum(dt)],'gear',p.gear(cuts(j))); %#ok<AGROW>
 clock=clock+sum(dt);
end
lastPhi=p.phi(end);if abs(lastPhi)>1e-12,phases{end+1}=struct('type','steer','start',clock,'duration',abs(lastPhi)/v.wmax,'s',p.s(end),'from',lastPhi,'to',0);clock=clock+abs(lastPhi)/v.wmax;end
events=[0;clock];for k=1:numel(phases),a=phases{k};events=[events;a.start;a.start+a.duration];if strcmp(a.type,'move'),events=[events;a.start+a.times];end;end %#ok<AGROW>
t=unique([linspace(0,clock,N)';events]);M=numel(t);S=zeros(M,1);speed=S;accel=S;phi=S;omega=S;
for k=1:numel(phases)
 a=phases{k};if k==numel(phases),mask=t>=a.start;else,mask=t>=a.start&t<a.start+a.duration;end;local=t(mask)-a.start;
 if strcmp(a.type,'steer')
  S(mask)=a.s;phi(mask)=a.from+(a.to-a.from)*local/a.duration;omega(mask)=(a.to-a.from)/a.duration;
 else
  index=discretize(local,[-inf;a.times(2:end-1);inf]);h=diff(a.times);ds=diff(a.s);acc=(a.v(2:end).^2-a.v(1:end-1).^2)./(2*ds);
  elapsed=local-a.times(index);S(mask)=a.s(index)+a.v(index).*elapsed+.5*acc(index).*elapsed.^2;
  speed(mask)=a.gear*(a.v(index)+acc(index).*elapsed);accel(mask)=a.gear*acc(index);
  S(mask)=min(max(S(mask),p.s(1)),p.s(end));phi(mask)=interp1(p.s,p.phi,S(mask),'linear');
  ix=discretize(S(mask),[-inf;p.s(2:end-1);inf]);slope=diff(p.phi)./diff(p.s);omega(mask)=slope(ix).*abs(speed(mask));
 end
end
q=struct('t',t,'x',interp1(p.s,p.x,S,'linear'),'y',interp1(p.s,p.y,S,'linear'),'theta',interp1(p.s,unwrap(p.theta),S,'linear'),'v',speed,'phi',phi,'a',accel,'omega',omega);
q.v([1 end])=0;q.phi([1 end])=0;
assert(max(abs(q.omega))<=v.wmax+1e-7&&max(abs(q.a))<=v.amax+1e-7);
end
