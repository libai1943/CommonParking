function [route,atlas,detail]=topoMap(q0,qp,qf,g,o)
% Sections III-A,B. All length calculations use metric coordinates.
pts=[g.starts;q0(1:2);qf(1:2);qp(1:2)];lo=min(pts)-o.padding;
stride=2^(o.levels-1);cells=ceil((max(pts)+o.padding-lo)/o.cell/stride)*stride;
[x,y]=meshgrid(lo(1)+((1:cells(1))-.5)*o.cell,lo(2)+((1:cells(2))-.5)*o.cell);
map=false(size(x));
for j=1:numel(g.polygons)
 p=g.polygons{j}.p;map=map|inpolygon(x,y,p(:,1),p(:,2));
end
map([1 end],:)=true;map(:,[1 end])=true; % finite local occupancy map boundary
K=o.levels;G=cell(K,1);D=G;F=true(size(map));L=G;routes=G;
for k=1:K
 if k>1,map=pool(map,'max');end
 scale=2^(k-1);h=scale*o.cell;G{k}=map;
 D{k}=double(bwdist(map))*h;F=F & repelem(D{k}<o.preserve,scale,scale);
 L{k}=struct('h',h,'lo',lo,'tree',{topoTiles(lo,h,size(map),o.tile)},'size',size(map));
end
cost=inf(K,1);npts=zeros(K,1);parts=nan(K,3);tracks=cell(K,1);
for k=1:K
 h=L{k}.h;if k>1,F=pool(F,'min');end
 a=G{k};u=imdilate(imerode(a,true(3)),true(3));a(~F)=u(~F);
 sk=bwmorph(~a,'thin',Inf) & ~G{k};[r,col]=find(sk);
 % Eq. 15 uses the core-point criterion only.
 if numel(r)<o.minPts,continue;end
 [labels,core]=dbscan([r col],o.epsCells,o.minPts);
 ix=core & labels>0 & D{k}(sub2ind(size(sk),r,col))>g.vehicle.lb/2+o.clearance;
 r=r(ix);col=col(ix);npts(k)=numel(r);if numel(r)<2,continue;end
 pos=lo+([col r]-.5)*h;
 [path,head,tail]=mainRoute(r,col,pos,q0,qp,g,o,h);
 if isempty(path),continue;end
 tracks{k}=pos(path,:);
 nodeDist=D{k}(sub2ind(size(sk),r(path),col(path)));
 len=sum(vecnorm(diff(pos(path,:)),2,2))+norm(q0(1:2)-head(1:2))+norm(qp(1:2)-tail(1:2));
 parts(k,:)=[numel(a)/numel(G{1}),len/max(1,norm(qp(1:2)-q0(1:2))),mean(1./nodeDist)];
 cost(k)=parts(k,:)*o.weights(:);
 routes{k}=struct('start',head,'finish',tail,'middle',pos(path,:),'level',k,'h',h);
end
[~,best]=min(cost);route=routes{best};atlas=L{best};
detail=struct('scores',cost,'scoreTerms',parts,'pointsPerScale',npts,'paths',{tracks},'origin',lo);
end
function v=pool(m,op)
v=m(1:2:end,1:2:end);
for r=1:2
 for c=1:2
  if strcmp(op,'max'),v=v|m(r:2:end,c:2:end);else,v=v&m(r:2:end,c:2:end);end
 end
end
end
function [path,a,b]=mainRoute(r,c,p,q0,qp,g,o,h)
% Project to the nearest physically usable skeleton vertices (Eq. 23).
n=numel(r);nodes=sparse(r,c,(1:n)',max(r)+1,max(c)+1);
row=[];col=[];w=[];
for d=[1 0;0 1;1 1;1 -1]'
 ids=find(c+d(2)>0);v=full(nodes(sub2ind(size(nodes),r(ids)+d(1),c(ids)+d(2))));
 j=v>0;row=[row;ids(j)];col=[col;v(j)];w=[w;ones(nnz(j),1)*norm(d)*h]; %#ok<AGROW>
end
network=graph(row,col,w,n);group=conncomp(network);
path=[];a=[];b=[];[~,order]=sort(sum((p-qp(1:2)).^2,2));
[ib,b]=nearestValid(order,p,q0,g,o);if isempty(ib),return;end
[~,order]=sort(sum((p-q0(1:2)).^2,2));order=order(group(order)==group(ib));
[ia,a]=nearestValid(order,p,q0,g,o);if isempty(ia),return;end
path=shortestpath(network,ia,ib);
end
function [i,q]=nearestValid(ids,p,q0,g,o)
i=[];q=[];
for j=ids(:)'
 % Local tangent of a branch, with the sign chosen in the driving frame.
 local=p(sum((p-p(j,:)).^2,2)<1.2^2,:);if size(local,1)<2,continue;end
 [~,~,U]=svd(local-mean(local,1),0);a=atan2(U(2,1),U(1,1));
 if cos(a-q0(3))<0,a=a+pi;end
 a=atan2(sin(a),cos(a));pose=[p(j,:) a];
 if hacg.FootprintFree(pose,g,o.clearance),i=j;q=pose;return;end
end
end
function tree=topoTiles(lo,h,shape,n)
% Static packed R-tree, with a rectangular leaf per base tile.
[x,y]=meshgrid(0:n:shape(2)-1,0:n:shape(1)-1);p=[x(:) y(:)];
boxes=[lo+h*p,lo+h*min(p+n,shape([2 1]))];tree={};
while true
 count=size(boxes,1);tree{end+1}=struct('rect',boxes,'fanout',8); %#ok<AGROW>
 if count==1,break;end
 parent=zeros(ceil(count/8),4);
 for i=1:size(parent,1)
  m=boxes((i-1)*8+1:min(i*8,count),:);parent(i,:)=[min(m(:,1:2),[],1) max(m(:,3:4),[],1)];
 end
 boxes=parent;
end
end

