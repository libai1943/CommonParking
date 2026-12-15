function [cost,inequality,values]=Measure(z,c,gears,o)
cp.Budget('check');
epigraph=numel(z)==8*numel(gears)-2;
if epigraph
 maximumCurvature=z(end-1);maximumRate=z(end);
 z=z(1:end-2);
else
 maximumCurvature=c.vehicle.kappa_max;maximumRate=o.curvatureDerivativeMax;
end
pieces=eta3.Decode(z,c.task,gears);
maxKappa=0;maxDerivative=0;length=0;inequality=zeros(0,1);
for jj=1:numel(pieces)
 piece=pieces(jj);u=linspace(0,1,o.segmentIntervals(jj)+1)';
 [q,speed,derivative]=eta3.Evaluate(piece,u);
 maxKappa=max(maxKappa,max(abs(q(:,4))));maxDerivative=max(maxDerivative,max(abs(derivative)));
 length=length+sum(eta3.IntegrateLength(piece,linspace(0,1,13)'));
 timed=eta3.Evaluate(piece,o.referenceClock.progress{jj});
 collisionPoses=timed(:,1:3);if jj>1,collisionPoses=collisionPoses(2:end,:);end
 [~,gap]=parking.FootprintClearance(collisionPoses,c,0);
 gap(isinf(gap))=1e6;
 inequality=[inequality;abs(q(:,4))-maximumCurvature;abs(derivative)-maximumRate; ...
  o.clearance-gap;o.minimumSpeed-speed]; %#ok<AGROW>
end
values=[maxKappa,maxDerivative,length];cost=o.weights*values';
if epigraph,cost=o.weights*[maximumCurvature;maximumRate;length];end
end
