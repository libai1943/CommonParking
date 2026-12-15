function [f,gradient,detail]=Objective(z,p)
% Analytic MINCO adjoint, including both sides of every movable cusp.
cp.Budget('check');
o=p.options;vehicle=p.caseData.vehicle;curvatureTarget=vehicle.kappa_max;if isfield(o,'curvatureReserve'),curvatureTarget=o.curvatureReserve*curvatureTarget;end;n=numel(p.segments);[T,dT]=dftpav.TimeMap(z(p.time_indices));
positions=[p.start(1:2);reshape(z(p.position_indices),n-1,2);p.goal(1:2)];headings=[p.start(3);z(p.angle_indices);p.goal(3)];
gradient=zeros(size(z));gp=zeros(n+1,2);gh=zeros(n+1,1);f=o.timeWeight*sum(T);pieces=cell(n,1);parts=[0 f 0];maxViolation=zeros(1,5);
totalTime=sum(T);phaseEdges=[0;cumsum(T(:))];query=p.fraction*totalTime;
phaseIds=discretize(query,[-Inf;phaseEdges(2:end-1);Inf]);
timingGradient=zeros(n,1);poses=nan(numel(query),3);

collisionVehicle=vehicle;if isfield(o,'collisionMargin'),margin=o.collisionMargin;assert(margin>=0);collisionVehicle.lf=vehicle.lf+margin;collisionVehicle.lr=vehicle.lr+margin;collisionVehicle.lb=vehicle.lb+2*margin;end;
body=[-collisionVehicle.lr -collisionVehicle.lb/2;collisionVehicle.lw+collisionVehicle.lf -collisionVehicle.lb/2;collisionVehicle.lw+collisionVehicle.lf collisionVehicle.lb/2;-collisionVehicle.lr collisionVehicle.lb/2];
for i=1:n
 seg=p.segments{i};M=seg.M;h=T(i)/M;eta=seg.gear;sys=seg.system;rhs=sys.B;
 v0=eta*o.gearSpeed*[cos(headings(i)) sin(headings(i))];v1=eta*o.gearSpeed*[cos(headings(i+1)) sin(headings(i+1))];
 rhs(sys.waypoint_rows,:)=reshape(z(seg.waypoint_indices),M-1,2);rhs(1,:)=positions(i,:);rhs(2,:)=h*v0;rhs(end-2,:)=positions(i+1,:);rhs(end-1,:)=h*v1;
 C=sys.A\rhs;gC=zeros(size(C));gTime=0;
 sampleIds=find(phaseIds==i);
 localClock=(query(sampleIds)-phaseEdges(i))/h;
 pieceIds=max(1,min(M,1+floor(localClock)));
 for j=1:M
  ids=6*(j-1)+(1:6);aC=C(ids,:);energy=sum(aC.*(sys.Q*aC),'all')/h^5;f=f+energy;parts(1)=parts(1)+energy;gC(ids,:)=2*sys.Q*aC/h^5;gTime=gTime-5*energy/h;
  selected=pieceIds==j;indices=sampleIds(selected);
  if isempty(indices),continue;end
  u=localClock(selected)-(j-1);B=dftpav.Basis(u,0);B1=dftpav.Basis(u,1);B2=dftpav.Basis(u,2);
  quad=ones(size(u));quad(indices==1|indices==numel(query))=.5;
  xy=B*aC;vel=B1*aC/h;acc=B2*aC/h^2;r=sum(vel.^2,2);dotva=sum(vel.*acc,2);crossva=vel(:,1).*acc(:,2)-vel(:,2).*acc(:,1);
  if any(r<1e-24)||~isfinite(f),f=Inf;gradient(:)=0;detail=struct();return;end
  dotV=[acc(:,2) -acc(:,1)];dotA=[-vel(:,2) vel(:,1)];
  G=[r-vehicle.vmax^2,dotva.^2./r-vehicle.amax^2,crossva.^2./r-o.lateralAcceleration^2,crossva.^2./r.^3-curvatureTarget^2];
  [loss,dl]=dftpav.Penalty(G,o.smoothing);maxViolation(1:4)=max(maxViolation(1:4),max(G,[],1));
  scale=(totalTime/(numel(query)-1))*quad;weighted=dl.*(o.feasibilityWeight*scale);gx=zeros(size(xy));
  poses(indices,:)=[xy atan2(eta*vel(:,2),eta*vel(:,1))];
  gv=weighted(:,1).*2.*vel + weighted(:,2).*(2*dotva./r.*acc-2*dotva.^2./r.^2.*vel) ...
    +weighted(:,3).*(2*crossva./r.*dotV-2*crossva.^2./r.^2.*vel) ...
    +weighted(:,4).*(2*crossva./r.^3.*dotV-6*crossva.^2./r.^4.*vel);
  ga=weighted(:,2).*(2*dotva./r.*vel)+weighted(:,3).*(2*crossva./r.*dotA)+weighted(:,4).*(2*crossva./r.^3.*dotA);
  penalty=o.feasibilityWeight*sum(scale.*sum(loss,2));
  tangent=eta*vel./sqrt(r);
  offsetX=tangent(:,1)*body(:,1)'-tangent(:,2)*body(:,2)';
  offsetY=tangent(:,1)*body(:,2)'+tangent(:,2)*body(:,1)';
  normalX=reshape(p.normal_x(indices,:),[],1,4);
  normalY=reshape(p.normal_y(indices,:),[],1,4);
  bounds=reshape(p.bounds(indices,:),[],1,4);
  Gobs=(xy(:,1)+offsetX).*normalX+(xy(:,2)+offsetY).*normalY-bounds;
  [lossObs,dlObs]=dftpav.Penalty(Gobs,o.smoothing);
  maxViolation(5)=max(maxViolation(5),max(Gobs,[],'all'));
  penalty=penalty+o.obstacleWeight*sum(scale.*lossObs,'all');
  cornerX=o.obstacleWeight*scale.*sum(dlObs.*normalX,3);
  cornerY=o.obstacleWeight*scale.*sum(dlObs.*normalY,3);
  gx=[sum(cornerX,2),sum(cornerY,2)];
  angularSlope=sum(offsetX.*cornerY-offsetY.*cornerX,2);
  gv=gv+(angularSlope./r).*[-vel(:,2),vel(:,1)];
  f=f+penalty;parts(3)=parts(3)+penalty;gC(ids,:)=gC(ids,:)+B'*gx+B1'*gv/h+B2'*ga/h^2;
  gTime=gTime-sum(gv.*vel+2*ga.*acc,'all')/h;
  jerk=dftpav.Basis(u,3)*aC/h^3;
  timeSlope=sum(gx.*vel+gv.*acc+ga.*jerk,2);
  timingGradient=timingGradient+penalty/totalTime+dot(timeSlope,p.fraction(indices));
  timingGradient(1:i-1)=timingGradient(1:i-1)-sum(timeSlope);
  timingGradient(i)=timingGradient(i)-dot(timeSlope,localClock(selected)/M);
 end
 Y=sys.A'\gC;gradient(seg.waypoint_indices)=reshape(Y(sys.waypoint_rows,:),[],1);
 gp(i,:)=gp(i,:)+Y(1,:);gp(i+1,:)=gp(i+1,:)+Y(end-2,:);
 gh(i)=gh(i)+dot(h*Y(2,:),eta*o.gearSpeed*[-sin(headings(i)) cos(headings(i))]);
 gh(i+1)=gh(i+1)+dot(h*Y(end-1,:),eta*o.gearSpeed*[-sin(headings(i+1)) cos(headings(i+1))]);
 gTime=gTime+dot(Y(2,:),v0)+dot(Y(end-1,:),v1);gradient(p.time_indices(i))=(gTime/M+o.timeWeight)*dT(i);
 pieces{i}=struct('coefficients',C,'duration',T(i),'piece_duration',h,'M',M,'gear',eta);
end
gradient(p.position_indices)=reshape(gp(2:end-1,:),[],1);gradient(p.angle_indices)=gh(2:end-1);
gradient(p.time_indices)=gradient(p.time_indices)+timingGradient.*dT(:);
detail=struct('segments',{pieces},'objective_terms',parts,'native_time_s',sum(T),'maximum_sampled_constraint_values',maxViolation,'boundary_positions',positions,'boundary_headings',headings);
if nargout>2
 detail.optimization_mesh=cp.CollisionMesh({poses},totalTime,'Global variable-duration MINCO time');
 detail.optimization_mesh.phase_owner=phaseIds;
end
end
