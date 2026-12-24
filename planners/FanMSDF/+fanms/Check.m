function report=Check(c,z,u,h,U,W,o,seed)
cp.Budget('check');
prediction=hpocp.Step(z(1:end-1,:),u,h,c.vehicle.lw);dynamic=max(abs(prediction-z(2:end,:)),[],'all');
t=c.task;boundary=[z(1,:)-[t.x0 t.y0 t.theta0 0 0];z(end,:)-[t.xf t.yf t.thetaf 0 0]];boundary(:,3)=atan2(sin(boundary(:,3)),cos(boundary(:,3)));
boundary=[boundary(1,:) boundary(2,1:4)];
v=c.vehicle;excess=[abs(z(:,4))-v.vmax;abs(z(:,5))-v.phimax;abs(u(:,1))-v.amax;abs(u(:,2))-v.wmax;o.minimumTime-h*size(u,1);h*size(u,1)-o.maximumTime];
excess=[excess;max(abs(z(:,1:2)-seed(:,1:2)),[],2)-o.band;abs(z(:,3)-seed(:,3))-o.turn];
B=[v.lw+v.lf v.lb/2;-v.lr v.lb/2;-v.lr -v.lb/2;v.lw+v.lf -v.lb/2];
pt=@(i,j)[z(i,1)+B(j,1).*cos(z(i,3))-B(j,2).*sin(z(i,3)),z(i,2)+B(j,1).*sin(z(i,3))+B(j,2).*cos(z(i,3))];
D=@(x)2*max(x,0);b=pt(U(:,1)+1,U(:,2));s=sum(b.*U(:,3:4),2);
g1=sum(b.*U(:,5:6),2)-U(:,9)-o.margin;w1=D(s-U(:,7)).*D(U(:,8)-s);
i=W(:,1)+1;cs=cos(z(i,3));sn=sin(z(i,3));s1=sum(W(:,4:5).*pt(i,W(:,2)),2);s2=sum(W(:,4:5).*pt(i,W(:,3)),2);
g2=(W(:,9)-z(i,1)).*(W(:,6).*cs-W(:,7).*sn)+(W(:,10)-z(i,2)).*(W(:,6).*sn+W(:,7).*cs)-W(:,8)-o.margin;
w2=D(s1-W(:,11)).*D(W(:,11)-s2);
[safe,dist]=parking.FootprintClearance(z(:,1:3),c,0);
inequality=max([0;excess;-g1.*w1;-g2.*w2]);endpoint=max(abs(boundary),[],'all');
report=struct('success',dynamic<=o.feasibilityTolerance&&endpoint<=o.feasibilityTolerance&&inequality<=o.feasibilityTolerance&&safe,'dynamics_error',dynamic,'boundary_error',endpoint,'inequality_violation',inequality,'minimum_body_gap',min(dist),'BtoO_active',nnz(w1),'OtoB_active',nnz(w2),'tf',h*size(u,1));
end