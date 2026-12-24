function [q,d]=scpsmPose(P,goal,parallel,g,o)
% Algorithm 1. Semantic entrance is first in clockwise order, breaking ties.
hits=zeros(1,4);b=P([2 3 4 1],:);
for k=1:4
 % Intersect closed line segments with each convex map polygon using SAT.
 S=[P(k,:);b(k,:)];edge=S(2,:)-S(1,:);normal=[-edge(2) edge(1)];
 for j=1:numel(g.polygons)
  poly=g.polygons{j};A=[poly.axes;normal];a=S*A';z=poly.p*A';
  if all(max(a)>=min(z)-1e-10 & min(a)<=max(z)+1e-10),hits(k)=hits(k)+1;end
 end
end
[~,k]=min(hits);M=(P(k,:)+b(k,:))/2;e=b(k,:)-P(k,:);u=[-e(2) e(1)]/norm(e);
if parallel
 % Slot long edge is an undirected line. Use its bearing consistent with
 % the target yaw (Eq. 6); this removes the pi ambiguity of its endpoints.
 angle=atan2(e(2),e(1))+pi;
 if cos(angle-goal(3))<0,angle=angle+pi;end
 angle=atan2(sin(angle),cos(angle));kNom=o.kParallel;
else
 angle=goal(3);kNom=o.kVertical;
end
q=[];offset=NaN;
for r=kNom:-o.adjustment:o.minimumK
 pose=[M+r*u angle];
 if hacg.FootprintFree(pose,g,o.clearance),q=pose;offset=r;break;end
end
d=struct('corners',P,'parallel',parallel,'edgeCollisionCounts',hits,'edge',k,'outward',u, ...
 'midpoint',M,'kNominal',kNom,'offset',offset,'waypoint',q);
end
