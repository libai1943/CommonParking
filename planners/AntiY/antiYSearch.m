function [arcs,info]=antiYSearch(q0,qf,g,p)
% Sec. III, Fig. 5, Tables 3 and 4. Both open lists are live throughout.
% The two tree orientations are physical vehicle yaw, not driving direction.
v=g.vehicle;pts=[q0(1:2);qf(1:2);g.starts];lo=min(pts)-p.apron;hi=max(pts)+p.apron;
dims=ceil((hi-lo)/p.xyBin)+1;nt=ceil(2*pi/p.yawBin);ns=prod(dims)*nt*2;
% For the heading difference the two angles use one common branch.
answer=1;if atan2(sin(q0(3)-qf(3)),cos(q0(3)-qf(3)))<0,answer=-1;end
ma=min(p.maxSteer,v.phimax);maxK=tan(ma)/v.lw;steering=linspace(-ma,ma,2*p.steerBins+1);
% Exact arc integration is the constant-steer limit of Eqs. (1)-(3).
s=(1:ceil(p.travel/p.spacing))'*(p.travel/ceil(p.travel/p.spacing));
arcs=zeros(0,2);N=p.maxNodes;Q=zeros(N,3);G=zeros(N,1);u=zeros(N,1);D=zeros(N,1);parent=zeros(N,1);
Q(1:2,:)=[q0;qf];D(1:2)=1;count=2;best=sparse(2*ns,1);
pair=[1 2];H={[],[]};F={[],[]};ready=false;attempts=0;accepted=0;
for i=1:2,best(index(Q(i,:),1,i))=eps;end
while all(pair>0) && count<N-4*numel(steering) && attempts<p.maxPairs && cp.Budget('remaining')>3.1
 cp.Budget('check');
 for tree=1:2
  a=pair(tree);q=Q(a,:);dou=3-2*tree;
  for d=[1 -1]
   for st=steering
    % Table 3 actual cost. No extra length term for forward motion.
    gn=G(a)+(d<0)*p.travel*p.reverse+(D(a)~=d)*p.switching+ ...
           p.steering*abs(st)+p.steerChange*abs(st-u(a));
    kap=tan(st)/v.lw;z=parking.IntegratePrimitive(q,d*s,kap);b=z(end,:);
    if any(b(1:2)<lo) || any(b(1:2)>hi),continue;end
    key=index(b,d,tree);
    if best(key)>0 && gn>=best(key)-1e-10,continue;end
    if ~antiYClear(z,g),continue;end
    % Table 4. The disfavoured turning region flips with search side.
    h=p.steerArea*(answer*dou*st*d>0);
    count=count+1;parent(count)=a;Q(count,:)=b;D(count)=d;u(count)=st;G(count)=gn;best(key)=gn+eps;
    H{tree}(end+1)=count;F{tree}(end+1)=gn+h;
   end
  end
  pair(tree)=0;
  while ~isempty(H{tree})
   [~,k]=min(F{tree});b=H{tree}(k);H{tree}(k)=[];F{tree}(k)=[];
   if G(b)<=best(index(Q(b,:),D(b),tree))+1e-10,pair(tree)=b;break;end
  end
  if pair(tree)==0,break;end
 end
 if ~all(pair>0),break;end
 attempts=attempts+1;from=Q(pair(1),:);to=Q(pair(2),:);
 [paths,cost]=hacg.ReedsSheppCandidates(from,to,maxK);
 [~,order]=sort(cost);
 for i=order(:)'
  if isempty(paths{i})||~isfinite(cost(i)),continue;end
  bridge=paths{i};
  curve=parking.SamplePrimitives(from,bridge,p.spacing);
  if any(curve(:,1:2)<lo | curve(:,1:2)>hi,'all'),continue;end
  if ~antiYClear(curve,g),continue;end
  ready=true;accepted=sum(abs(bridge(:,1)));break;
 end
 if ready
  left=traceback(pair(1));right=flipud(traceback(pair(2)));right(:,1)=-right(:,1);
  arcs=[left;bridge;right];break
 end
end
info=struct('attemptedPairs',attempts,'generated',count,'bounds',[lo;hi],'bridgeLength',accepted, ...
 'solved',ready,'headingSign',answer,'frontier',pair);
if ready,info.meet=Q(pair,:);info.actualCosts=G(pair);info.joinLengths=[size(left,1) size(bridge,1) size(right,1)];end
 function key=index(x,d,side)
  ij=floor((x(1:2)-lo)/p.xyBin)+1;it=mod(round(x(3)*nt/(2*pi)),nt);
  key=ij(1)+dims(1)*(ij(2)-1+dims(2)*(it+nt*(d<0)))+ns*(side-1);
 end
 function seq=traceback(k)
  seq=zeros(0,2);
  while parent(k)>0
   seq=[D(k)*p.travel tan(u(k))/v.lw;seq];k=parent(k); %#ok<AGROW>
  end
 end
end
