function result=Plan_IMPlanner(c)
% Chen et al., IEEE TIM 74 (2025), 8503912, DOI 10.1109/TIM.2025.3547534.
% Section IV (one complete static observation) and Section V A-C.
% See XJTU-ASIC/IM-Planner/src/iha/include/iha/iha.hpp for the two queues,
% shortest RS connection, progressive primitive tests and cost components.
c=cp.PlanningCase(c);t=c.task;cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('IMPlanner',c.id,'path');
P=struct('res',0.085,'block',16,'padding',8,'bins',144,'angles',5,'steps',9, ...
 'obsWeight',1.1,'steerWeight',0.3,'keepWeight',.10,'minKeep',10,'reverseWeight',0.2, ...
 'heuristicWeight',0.08,'steerRatio',0.8,'maxPairs',31000,'shotSpacing',.035);
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];disc=cp.CoveringDiscs(v,4,2);
M=patchMap(c,q0,qf,P);
result.diagnostics=struct('settings',P,'mapOrigin',M.lo,'mapShape',[M.nx M.ny], ...
 'sizePatches',[M.nx/P.block M.ny/P.block],'cover',disc,'stepBasic',sqrt(2)*P.res);
if ~all(check([q0;qf],M,disc)),result.status.code='disk_endpoint';return;end
[arcs,info]=pairedSearch(q0,qf,M,v,P,disc);
result.diagnostics.search=info;
if isempty(arcs),result.status.code='search_exhausted';return;end
result.path=cp.PathFromArcs(q0,arcs,v,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','solved','message','Paired frontiers joined by shortest RS curve.');
result.solver.success=true;
end

function M=patchMap(c,q0,qf,P)
% The complete obstacle set is supplied in one batch in a static task.
% Exact Euclidean distances to occupied grid centres replace incremental
% distance propagation. Store/query contiguous grid patches, not a sensor log.
G=hacg.PrepareGeometry(c);pts=[G.starts;q0(1:2);qf(1:2)];
lo=min(pts)-P.padding;dims=ceil((max(pts)+P.padding-lo)/P.res/P.block)*P.block;
nx=dims(1);ny=dims(2);[x,y]=ndgrid(lo(1)+((1:nx)-.5)*P.res,lo(2)+((1:ny)-.5)*P.res);
occ=false(nx,ny);
for j=1:numel(G.polygons)
 b=G.polygons{j}.p;occ=occ|inpolygon(x,y,b(:,1),b(:,2));
end
D=double(bwdist(occ))*P.res;
% Official reference implementation constructs a four-neighbour lookup
% from the initial vertex. Use the same origin and front queue assignment.
s=floor((q0(1:2)-lo)/P.res)+1;
H=double(bwdistgeodesic(~occ,s(2),s(1),'cityblock'))*P.res;
H(~isfinite(H))=sum(dims)*P.res;
z=P.block;slot=reshape(permute(reshape(1:numel(D),z,z,nx/z,ny/z),[1 3 2 4]),nx,ny);
patches=zeros(size(D));patches(slot)=D;
M=struct('nx',nx,'ny',ny,'h',P.res,'lo',lo,'patches',patches(:),'address',slot,'H',H(:));
end

function [arcs,info]=pairedSearch(a,b,M,v,P,disc)
arcs=[];limit=P.maxPairs;dirs=[ones(1,P.angles),-ones(1,P.angles)];
dh=sqrt(2)*M.h;angle=atan(v.lw*v.kappa_max*P.steerRatio);
steer=repmat(linspace(-angle,angle,P.angles),1,2);kap=tan(steer)/v.lw;
% Exact constant-curvature increments integrate Eq. 5.
ss=(1:P.steps)'*dh.*dirs;theta=ss.*kap;
xx=ss.*sinc(theta/pi);yy=ss.*sinc(theta/(2*pi)).*sin(theta/2);
D=size(theta,2);K=limit*D*2+2;
Q=zeros(K,3);Q(1:2,:)=[a;b];parent=zeros(K,1);lengths=zeros(K,1);angleAt=zeros(K,1);
gear=zeros(K,1);keep=gear;cost=gear;ids=gear;ranking=gear;count=2;next=[1 2];pri={0 0};fringe={1 2};
% Fixed-capacity open-address index. Keep the full key to resolve all collisions.
bucket=2*K+1;best=zeros(bucket,2);seen=zeros(bucket,2);
info=struct('pairs',0,'vertices',0,'frontCount',0,'bridgeLength',NaN,'backCount',0);
for it=1:limit
 if cp.Budget('remaining')<3.5,break;end
 for side=1:2
  while true
   if isempty(fringe{side}),info.vertices=count;return;end
   [~,k]=min(pri{side});cur=fringe{side}(k);
   fringe{side}(k)=[];pri{side}(k)=[];
   if cur<3 || best(ids(cur),side)==cur,break;end
  end
  if cur>=3,best(ids(cur),side)=-1;end
  next(side)=cur;
 end
 info.pairs=it;
 [shots,costs]=hacg.ReedsSheppCandidates(Q(next(1),:),Q(next(2),:),v.kappa_max*P.steerRatio);
 [len,j]=min(costs);
 if ~isempty(j) && isfinite(len)
  mid=shots{j};xyz=parking.SamplePrimitives(Q(next(1),:),mid,P.shotSpacing);
  if all(check(xyz,M,disc))
   aa=walk(next(1));bb=walk(next(2));bb=flipud(bb);bb(:,1)=-bb(:,1);
   arcs=[aa;mid;bb];info.vertices=count;info.frontCount=size(aa,1);
   info.backCount=size(bb,1);info.bridgeLength=len;return;
  end
 end
 for side=1:2
  cur=next(side);p=Q(cur,:);ct=cos(p(3));st=sin(p(3));
  x=p(1)+ct*xx-st*yy;y=p(2)+st*xx+ct*yy;h=p(3)+theta;
  [mask,obs,idx]=check([x(:) y(:) h(:)],M,disc);
  live=reshape(mask,P.steps,D);run=sum(cumprod(live,1),1);
  inverse=reshape(1./max(obs,M.h/2),P.steps,D);
  for k=find(run>0)
   n=run(k);at=n+P.steps*(k-1);d=dirs(k)*(3-2*side);
   yaw=h(at);key=idx(at)+M.nx*M.ny*(floor(mod(yaw,2*pi)*P.bins/(2*pi))+P.bins*(d<0));
   address=mod(key,bucket)+1;
   while seen(address,side)~=0 && seen(address,side)~=key,address=mod(address,bucket)+1;end
   id=best(address,side);if id<0,continue;end
   held=n+(gear(cur)==d)*keep(cur);
   motion=n*dh*(1+P.reverseWeight*(d<0))*(1+P.keepWeight*max(0,P.minKeep-held)) ...
     *(1+P.steerWeight*abs(angleAt(cur)-steer(k)));
   g=cost(cur)+motion;score=g+P.obsWeight*mean(inverse(1:n,k));
   if side==1,score=score+P.heuristicWeight*M.H(idx(at));end
   if id>0 && score>=ranking(id),continue;end
   count=count+1;parent(count)=cur;Q(count,:)=[x(at) y(at) yaw];
   lengths(count)=ss(at);angleAt(count)=steer(k);gear(count)=d;keep(count)=held;cost(count)=g;
   ids(count)=address;ranking(count)=score;seen(address,side)=key;best(address,side)=count;
   fringe{side}(end+1)=count;pri{side}(end+1)=score;
  end
 end
end
info.vertices=count;
 function r=walk(i)
  r=zeros(0,2);
  while i>2,r=[lengths(i),tan(angleAt(i))/v.lw;r];i=parent(i);end %#ok<AGROW>
 end
end

function [ok,range,idx]=check(q,M,disc)
ct=cos(q(:,3));st=sin(q(:,3));dx=disc.offsets(:,1)';dy=disc.offsets(:,2)';
ii=floor((q(:,1)+ct.*dx-st.*dy-M.lo(1))/M.h);
jj=floor((q(:,2)+st.*dx+ct.*dy-M.lo(2))/M.h);
inside=all(ii>=0 & ii<M.nx & jj>=0 & jj<M.ny,2);
id=max(1,min(M.nx*M.ny,1+ii+jj*M.nx));
ok=inside & all(M.patches(M.address(id))>disc.radius,2);
if nargout>1
 idx=1+floor((q(:,1)-M.lo(1))/M.h)+M.nx*floor((q(:,2)-M.lo(2))/M.h);
 idx=max(1,min(M.nx*M.ny,idx));range=M.patches(M.address(idx));
end
end

