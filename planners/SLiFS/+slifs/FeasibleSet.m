function [A,b,minimumGap]=FeasibleSet(z,c,options)
% Eqs. (11)-(13): all circle positions are affine in P and the last centre.
cp.Budget('check');
N=options.nodes;D=7*N+1;q=reshape(z(1:7*N),N,7);polygons=parking.PolygonData(c);
if isfield(options,'discPartitions')
 discs=cp.CoveringDiscs(c.vehicle,options.discPartitions(1),options.discPartitions(2));
else,discs=cp.CoveringDiscs(c.vehicle,options.circles,1);end
liftOffset=c.vehicle.length-c.vehicle.length/(2*options.circles)-c.vehicle.lr;
ratio=discs.offsets(:,1)/liftOffset;lateral=discs.offsets(:,2)/liftOffset;
count=N*polygons.count*discs.count;minimumGap=inf;
columns=zeros(count,4);values=columns;b=zeros(count,1);
for circle=1:discs.count
 fraction=ratio(circle);side=lateral(circle);arm=q(:,6:7)-q(:,1:2);points=q(:,1:2)+fraction*arm+side*[-arm(:,2),arm(:,1)];
 for obstacle=1:polygons.count
  [normal,support,distance]=slifs.Support(points,polygons.vertices{obstacle});minimumGap=min(minimumGap,min(distance-discs.radius-options.clearance));
  r=((circle-1)*polygons.count+obstacle-1)*N+(1:N)';b(r)=-support-discs.radius-options.clearance;
  cols=[(1:N)',N+(1:N)',5*N+(1:N)',6*N+(1:N)'];vals=-[normal(:,1)*(1-fraction)-side*normal(:,2),normal(:,2)*(1-fraction)+side*normal(:,1),normal(:,1)*fraction+side*normal(:,2),normal(:,2)*fraction-side*normal(:,1)];
  columns(r,:)=cols;values(r,:)=vals;
 end
end
A=sparse(repmat((1:count)',4,1),columns(:),values(:),count,D);
end
