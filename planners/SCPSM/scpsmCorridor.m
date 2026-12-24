function [C,d]=scpsmCorridor(g,start,wp,o)
% III-B. Expand axis-aligned local boxes in eight directions on a static
% map; the seed centre lies EXACTLY at Ps, so no snapped origin is needed.
h=o.mapStep;r=o.boxHalfSize;dilation=o.obstacleInflation;
A=[start(1:2);wp(1:2);g.starts];low=floor((min(A)-6-start(1:2))/h);
high=ceil((max(A)+6-start(1:2))/h);sz=high-low+1;
[X,Y]=ndgrid(start(1)+(low(1):high(1))*h,start(2)+(low(2):high(2))*h);
allowed=true(sz);
for k=1:numel(g.polygons)
 poly=g.polygons{k};ax=[eye(2);poly.axes];proj=poly.p*ax';
 extent=abs(ax)*r'+dilation;outside=false(sz);
 for j=1:size(ax,1)
  mid=ax(j,1)*X+ax(j,2)*Y;
  outside=outside | mid<min(proj(:,j))-extent(j) | mid>max(proj(:,j))+extent(j);
 end
 allowed=allowed & outside;
end
origin=sub2ind(sz,1-low(1),1-low(2));ok=allowed(origin);
visited=false(sz);visited(origin)=ok;frontier=visited;
while any(frontier(:))
 cp.Budget('check');
 frontier=conv2(double(frontier),ones(3),'same')>0 & allowed & ~visited;
 visited=visited | frontier;
end
% Keep every reachable box. Query as a union, not the frontier count.
rad=floor(r/h+1e-10);mask=conv2(double(visited),ones(2*rad+1),'same')>0;
C=struct('origin',start(1:2)+low*h,'dims',sz,'ds',h,'mask',mask);
d=struct('originValid',ok,'boxCount',nnz(visited),'cells',nnz(mask),'step',h,'shape',sz);
end
