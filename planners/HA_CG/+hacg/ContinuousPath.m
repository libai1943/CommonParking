function [p,mesh]=ContinuousPath(c,raw)
% Reconstruct the CG biarcs with continuous curvature within each direction.
% A symmetric arc-length filter is followed by local endpoint matching.
% Positions, headings and steering all come from the same curvature integral.
P=raw.primitives;P=P(abs(P(:,1))>1.e-10,:);
g=sign(P(:,1));cuts=[1;find(diff(g)~=0)+1;numel(g)+1];
start=[c.task.x0 c.task.y0 c.task.theta0];v=c.vehicle;
runs=cell(numel(cuts)-1,1);s=0;points=start;gear=zeros(0,1);curv=[];cusps=1;
for j=1:numel(runs)
 block=P(cuts(j):cuts(j+1)-1,:);d=sign(block(1,1));
 S=[0;cumsum(abs(block(:,1)))];L=S(end);
 heading=[0;cumsum(abs(block(:,1)).*block(:,2))];
 endPose=cp.ArcPose(start,block,L);
 u=linspace(0,1,max(4,ceil(L/.01))+1)';
 avg=@(x)interp1(S,heading,x,'linear','extrap');
 ok=false;
 for half=[.25 .125 .0625 .03125]
  k0=(avg(L*u+half)-avg(L*u-half))/(2*half);
  a=zeros(3,1);
  for it=1:16
   [z,xyz,k,h]=integrate(a);
   if max(abs(z))<1e-10,ok=true;break;end
   M=zeros(3);
   for m=1:3,b=a;b(m)=b(m)+1e-6;M(:,m)=(integrate(b)-z)/1e-6;end
   if rcond(M)<1e-11,break;end
   a=a-M\z;
   if abs(a(1))>.04,break;end
  end
  if ok,break;end
 end
 assert(ok,'CG curvature reconstruction could not match the gear endpoints.');
 n=numel(k)-1;
 runs{j}=struct('x',xyz(:,1),'y',xyz(:,2),'theta',xyz(:,3),'k',k,'step',h,'gear',d);
 s=[s;s(end)+h*(1:n)'];points=[points;xyz(2:end,:)];
 if j==1,curv=k;else,curv=[curv;k(2:end)];end
 gear=[gear;d*ones(n,1)];cusps(end+1,1)=numel(s);
 start=xyz(end,:);
end
p=struct('s',s,'x',points(:,1),'y',points(:,2),'theta',points(:,3), ...
 'gear',gear,'phi',atan(v.lw*curv),'cusp_indices',cusps,'geometry',struct('type','cg_curvature','runs',{runs}));
q=hacg.Profile(p,v,400,false);
mesh=struct('t',q.t,'poses',[q.x q.y q.theta],'phase_counts',400,'phase_durations',q.t(end), ...
 'phase_step_s',q.t(end)/399,'clock_kind','Uniform evaluation clock on the reconstructed CG path');
 function [res,x,k,h]=integrate(b)
  h=L*(1+b(1))/(numel(u)-1);
  k=max(-v.kappa_max,min(v.kappa_max,k0+b(2)+b(3)*(2*u-1)));
  theta=start(3)+[0;cumsum((d*h/2)*(k(1:end-1)+k(2:end)))];
  mid=(theta(1:end-1)+theta(2:end))/2+(d*h/8)*(k(1:end-1)-k(2:end));
  tangent=[cos(theta) sin(theta)];
  xy=start(1:2)+[0 0;cumsum((d*h/6)*(tangent(1:end-1,:)+4*[cos(mid) sin(mid)]+tangent(2:end,:)),1)];
  x=[xy theta];
  res=(x(end,:)-endPose)'./[L;L;L];
 end
end
