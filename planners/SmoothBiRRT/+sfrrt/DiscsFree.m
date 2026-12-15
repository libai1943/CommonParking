function [free,gap]=DiscsFree(q,polygons,centres,radius)
cp.Budget('check');
% Exact signed point-to-rectangle distance in the local obstacle axes.
% Reuse only the obstacle axes. Nonrectangular inputs use the polygon code.
persistent last boxes
if isempty(last)||~isequal(polygons,last)
 boxes=zeros(numel(polygons),6);last=polygons;
 for k=1:numel(polygons)
  p=polygons{k};if size(p,1)~=4,boxes=[];break;end
  u=p(2,:)-p(1,:);v=p(4,:)-p(1,:);lu=norm(u);lv=norm(v);
  if lu*lv==0||abs(dot(u,v))>1e-11||norm(p(3,:)-p(1,:)-u-v)>1e-11,boxes=[];break;end
  boxes(k,:)=[(p(1,:)+p(3,:))/2,u/lu,lu/2,lv/2];
 end
end
x=q(:,1)+cos(q(:,3))*centres(:,1)'-sin(q(:,3))*centres(:,2)';y=q(:,2)+sin(q(:,3))*centres(:,1)'+cos(q(:,3))*centres(:,2)';
x=x(:);y=y(:);gap=inf(size(x));
if ~isempty(boxes)
 for k=1:size(boxes,1)
  b=boxes(k,:);rx=x-b(1);ry=y-b(2);
  dx=abs(rx*b(3)+ry*b(4))-b(5);dy=abs(ry*b(3)-rx*b(4))-b(6);
  gap=min(gap,sqrt(max(dx,0).^2+max(dy,0).^2)+min(max(dx,dy),0)-radius);
 end
 free=all(gap>0);return;
end
for j=1:numel(polygons)
 p=polygons{j};[inside,on]=inpolygon(x,y,p(:,1),p(:,2));dist=inf(size(x));
 for k=1:size(p,1)
  a=p(k,:);delta=p(mod(k,size(p,1))+1,:)-a;t=max(0,min(1,((x-a(1))*delta(1)+(y-a(2))*delta(2))/sum(delta.^2)));
  dist=min(dist,hypot(x-a(1)-t*delta(1),y-a(2)-t*delta(2)));
 end
 dist(inside|on)=-dist(inside|on);gap=min(gap,dist-radius);
end
free=all(gap>0);
end
