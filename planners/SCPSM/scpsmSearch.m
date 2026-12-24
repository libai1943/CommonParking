function [arcs,info]=scpsmSearch(start,goal,g,p,ds,boxes)
% Hybrid A* search with the two different scopes of Sec. III-B and III-C.
% The intrinsic search pattern follows CommonParking's hybrid A* search
% (parking.SearchHybridAStar); motion and RS geometry come from its libraries.
globalStage=~isempty(boxes);v=g.vehicle;pts=[start(1:2);goal(1:2);g.starts];
lo=min(pts)-6;hi=max(pts)+6;dims=ceil((hi-lo)/ds)+1;nt=ceil(2*pi/p.yawBin);if ~globalStage,nt=ceil(2*pi/p.localYaw);end
arcs=zeros(0,2);expanded=0;nodes=1;tick=tic;
if globalStage,step=p.globalStep;period=p.globalConnectEvery;
else,step=p.localStep;period=p.localConnectEvery;end
cost=sparse(prod(dims)*nt*2,1);N=p.maxNodes;
pose=zeros(N,3);pose(1,:)=start;parent=zeros(N,1);G=zeros(N,1);motion=zeros(N,2);
heap=1;f=0;finish=0;tail=zeros(0,2);kmax=v.kappa_max*p.curvatureFraction;
turns=linspace(-kmax,kmax,p.steeringCount);samples=linspace(0,step,ceil(step/p.checkStep)+1);
while ~isempty(heap) && expanded<p.maxExpand && nodes<N-2*p.steeringCount && cp.Budget('remaining')>3.1
 [~,pos]=min(f);cur=heap(pos);heap(pos)=[];f(pos)=[];
 a=pose(cur,:);u=motion(cur,:);prev=sign(u(1));key=index(a,prev);
 if cost(key)>0 && G(cur)>cost(key)+1e-10,continue;end
 expanded=expanded+1;
 if expanded==1 || mod(expanded,period)==0
  [paths,costs]=hacg.ReedsSheppCandidates(a,goal,kmax);
  [~,ord]=sort(costs);
  for j=ord(:)'
   candidate=paths{j};
   if isempty(candidate) || ~isfinite(costs(j)),continue;end
   if costs(j)>p.connectorLimit && any(abs(candidate(:,2))>1e-8),continue;end
   if globalStage && candidate(end,1)<0,continue;end % dir_p=+1
   q=parking.SamplePrimitives(a,candidate,p.checkStep);
   if ~free(q),continue;end
   finish=cur;tail=candidate;break
  end
  if finish>0,break;end
 end
 for gear=[1 -1]
  for k=turns
   q=parking.IntegratePrimitive(a,gear*samples,k);b=q(end,:);
   if any(b(1:2)<lo) || any(b(1:2)>hi),continue;end
   idx=index(b,gear);
   gn=G(cur)+step*(1+p.reverseCost*(gear<0))+p.switchCost*(prev~=0 && prev~=gear)+ ...
      p.steerCost*abs(atan(v.lw*k)-atan(v.lw*u(2)));
   if cost(idx)>0 && gn>=cost(idx)-1e-10,continue;end
   if ~free(q),continue;end
   if globalStage,h=sum(abs(b(1:2)-goal(1:2)));
   else,h=p.localWeight*hacg.ReedsSheppDistance(b,goal,kmax);end
   nodes=nodes+1;pose(nodes,:)=b;parent(nodes)=cur;G(nodes)=gn;motion(nodes,:)=[gear*step k];
   cost(idx)=gn;heap(end+1)=nodes;f(end+1)=gn+h; %#ok<AGROW>
  end
 end
end
if finish>0
 k=finish;arcs=tail;
 while parent(k)>0,arcs=[motion(k,:);arcs];k=parent(k);end %#ok<AGROW>
end
info=struct('expanded',expanded,'generated',nodes,'searchSeconds',toc(tick), ...
 'resolution',ds,'estimatedGridBytes',36*nt*prod(dims),'length',sum(abs(arcs(:,1))));
 function z=index(x,d)
  ij=floor((x(1:2)-lo)/ds)+1;it=mod(round(x(3)*nt/(2*pi)),nt);
  z=ij(1)+dims(1)*(ij(2)-1+dims(2)*(it+nt*(d<0)));
 end
 function pass=free(q)
  if globalStage
   ij=round((q(:,1:2)-boxes.origin)/boxes.ds)+1;
   if any(ij<1 | ij>boxes.dims,'all') || ~all(boxes.mask(ij(:,1)+boxes.dims(1)*(ij(:,2)-1)))
    pass=false;return
   end
  end
  pass=hacg.FootprintFree(q,g,p.clearance);
 end
end


