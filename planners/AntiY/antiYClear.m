function ok=antiYClear(q,g)
% III-D. A circle screens out distant polygons. Rotate surviving convex
% polygons into the body frame and keep all SAT axes, including polygon
% edge normals so a crossing edge never slips through a vertex-only test.
ok=true;ct=cos(q(:,3));st=sin(q(:,3));cx=q(:,1)+g.offset*ct;cy=q(:,2)+g.offset*st;
for j=1:numel(g.polygons)
 b=g.polygons{j};a=b.aabb;
 dx=max(0,max(a(1,1)-cx,cx-a(2,1)));dy=max(0,max(a(1,2)-cy,cy-a(2,2)));
 mask=dx.*dx+dy.*dy<=g.radius^2;
 if ~any(mask),continue;end
 X=cx(mask);Y=cy(mask);C=ct(mask);S=st(mask);
 px=b.p(:,1)'-X;py=b.p(:,2)'-Y;
 xx=px.*C+py.*S;yy=py.*C-px.*S;
 near=min(xx,[],2)<=g.half(1) & max(xx,[],2)>=-g.half(1) & min(yy,[],2)<=g.half(2) & max(yy,[],2)>=-g.half(2);
 if ~any(near),continue;end
 mid=X(near)*b.axes(:,1)'+Y(near)*b.axes(:,2)';
 span=g.half(1)*abs(C(near)*b.axes(:,1)'+S(near)*b.axes(:,2)')+ ...
      g.half(2)*abs(C(near)*b.axes(:,2)'-S(near)*b.axes(:,1)');
 if any(all(mid-span<=b.hi' & mid+span>=b.lo',2)),ok=false;return;end
end
end
