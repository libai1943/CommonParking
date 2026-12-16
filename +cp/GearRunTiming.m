function q=GearRunTiming(c,raw,N,uniform)
% Keep the submitted pose curve. Filter the feedforward steering reference
% within each gear run only. A curvature jump does not prescribe an instant
% steering change. Tracking error against the original geometry is scored.
v=c.vehicle;P=raw.primitives;P=P(abs(P(:,1))>1e-10,:);
assert(~isempty(P));sg=sign(P(:,1));cuts=[1;find(diff(sg)~=0)+1;size(P,1)+1];
pos=[0;cumsum(abs(P(:,1)))];segments={};last=0;
for j=1:numel(cuts)-1
 idx=cuts(j):cuts(j+1)-1;arcs=P(idx,:);S=[0;cumsum(abs(arcs(:,1)))];L=S(end);
 s=linspace(0,L,max(3,ceil(L/.02)+1))';ds=diff(s);
 % Box average of steering versus mileage, extending each end constantly.
 half=.25;angles=atan(v.lw*arcs(:,2));
 cumulative=[0;cumsum(angles.*diff(S))];
 integral=@(u)interp1(S,cumulative,u,'linear','extrap');
 phi=(integral(s+half)-integral(s-half))/(2*half);
 phi=min(v.phimax,max(-v.phimax,phi));
 if max(abs(angles-angles(1)))<1e-12,phi(:)=angles(1);end
 holdTime=abs(phi(1)-last)/v.wmax;
 if holdTime>1e-9
  segments{end+1}=struct('during',holdTime,'s',pos(idx(1)),'phi',[last;phi(1)]);
 end
 slope=diff(phi)./ds;
 cap=min(v.vmax,v.wmax./max(abs(slope),1e-12));
 u=min([Inf;cap],[cap;Inf]);u([1 end])=0;
 for k=2:numel(s),u(k)=min(u(k),sqrt(u(k-1)^2+2*v.a_accel*ds(k-1)));end
 for k=numel(s)-1:-1:1,u(k)=min(u(k),sqrt(u(k+1)^2+2*v.a_brake*ds(k)));end
 dt=2*ds./(u(1:end-1)+u(2:end));assert(all(dt>0 & isfinite(dt)));
 seg=struct('during',sum(dt),'s',pos(idx(1))+s,'v',u,'a',diff(u)./dt, ...
  'time',[0;cumsum(dt)],'gear',sg(idx(1)),'phi',phi,'slope',slope);
 segments{end+1}=seg;last=phi(end);
end
% Only the numerical warm start reserves an end reset for solvers that fix it.
if uniform && abs(last)>1e-9
 segments{end+1}=struct('during',abs(last)/v.wmax,'s',pos(end),'phi',[last;0]);
end
dur=cellfun(@(x)x.during,segments)';K=numel(dur);
if uniform
 % At least two intervals are needed to represent a move between
 % two zero-speed endpoints, even for a submillimetre reversal.
 mincount=1+cellfun(@(seg)isfield(seg,'time'),segments)';
 assert(N-1>=sum(mincount));
 h=sum(dur)/(N-1);lo=h;hi=h;
 while sum(max(mincount,ceil(dur/hi)))>N-1,hi=hi*2;end
 for it=1:56
  h=(lo+hi)/2;if sum(max(mincount,ceil(dur/h)))>N-1,lo=h;else,hi=h;end
 end
 h=hi*(1+1e-12);count=max(mincount,ceil(dur/h));
 while sum(count)<N-1,[~,k]=max(dur./count);count(k)=count(k)+1;end
 t=(0:N-1)'*h;edges=[0;cumsum(count)]*h;
else
 edges=[0;cumsum(dur)];events=edges;
 for j=1:K
  a=segments{j};if isfield(a,'time'),events=[events;edges(j)+a.time(2:end-1)];end
 end
 fine=linspace(0,edges(end),N)';fine=fine(abs(fine-interp1(events,events,fine,'nearest'))>1e-9);
 t=sort([events;fine]);assert(all(diff(t)>0));
end
m=zeros(size(t));w=m;phi=m;a=m;rate=m;
for j=1:K
 seg=segments{j};factor=(edges(j+1)-edges(j))/dur(j);
 mask=t>=edges(j)&(t<edges(j+1)|j==K);u=max(0,min((t(mask)-edges(j))/factor,dur(j)));
 if isfield(seg,'time')
  ix=discretize(u,seg.time);ix(isnan(ix))=numel(seg.a);
  tau=u-seg.time(ix);sv=seg.v(ix)+tau.*seg.a(ix);
  dist=tau.*(seg.v(ix)+sv)/2;m(mask)=seg.s(ix)+dist;
  phi(mask)=seg.phi(ix)+dist.*seg.slope(ix);
  w(mask)=seg.gear*sv/factor;a(mask)=seg.gear*seg.a(ix)/factor^2;
  rate(mask)=seg.slope(ix).*sv/factor;
 else
  m(mask)=seg.s;phi(mask)=seg.phi(1)+u*diff(seg.phi)/dur(j);rate(mask)=diff(seg.phi)/(factor*dur(j));
 end
end
w([1 end])=0;phi(1)=0;m(end)=pos(end);a(end)=0;rate(end)=0;
if uniform,phi(end)=0;end
xyz=cp.ArcPose([c.task.x0 c.task.y0 c.task.theta0],P,m);
assert(max(abs(rate))<=v.wmax+1e-7 && max(abs(w))<=v.vmax+1e-7 && max(abs(a))<=v.amax+1e-7);
q=struct('t',t,'x',xyz(:,1),'y',xyz(:,2),'theta',xyz(:,3),'v',w,'phi',phi,'a',a,'omega',rate);
end
