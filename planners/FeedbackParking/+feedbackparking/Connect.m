function con = Connect(a,ka,b,kb,c,g,o)
% Source p.7-8 quintic endpoint connection, parameterized by local yn.
% Corrected sign: x''(y)=-kappa/sin(psi)^3 follows directly from Eq.4.
cp.Budget('check');
con=struct('success',false,'code','not_run','q',[],'kappa',[], ...
    'gear',[],'ds',[],'coefficients',[],'endpoint_curvature_error',[]);
D=b(2)-a(2);
if abs(D)<0.05,con.code='degenerate_connection_interval';return;end
if min(sin([a(3),b(3)]))<0.8,con.code='connection_heading_outside_chart';return;end
dx=[cot(a(3)),cot(b(3))];ddx=[-ka/sin(a(3))^3,-kb/sin(b(3))^3];
% x(tau)=a0+...+a5*tau^5, tau=(y-yA)/D; stable unit interval.
co=[a(1);D*dx(1);D^2*ddx(1)/2;zeros(3,1)];
A=[1,1,1;3,4,5;6,12,20];
co(4:6)=A\[b(1)-sum(co(1:3));D*dx(2)-co(2)-2*co(3);D^2*ddx(2)-2*co(3)];
nt=max(2,ceil(2*abs(D)/o.connectionSpacing));tau=linspace(0,1,nt+1)';
x=polyval(flipud(co),tau);p=polyval([5*co(6),4*co(5),3*co(4),2*co(3),co(2)],tau)/D;
pp=polyval([20*co(6),12*co(5),6*co(4),2*co(3)],tau)/D^2;
y=a(2)+D*tau;theta=atan2(ones(size(p)),p);kap=-pp./(1+p.^2).^(3/2);
q=[x,y,theta];kapmax=tan(c.vehicle.phimax)/c.vehicle.lw;
con.coefficients=co;con.endpoint_curvature_error=[kap(1)-ka,kap(end)-kb];
if max(abs(kap))>kapmax+1e-9,con.code='connection_curvature_limit';return;end
[safe,~]=parking.FootprintClearance(q,c,o.clearance);
if ~safe,con.code='connection_collision';return;end
for j=1:size(q,1)
    body=parking.VehiclePolygon(q(j,:),c.vehicle);
    if any(body(:,1)<g.bounds(1,1) | body(:,1)>g.bounds(1,2) | body(:,2)<g.bounds(2,1) | body(:,2)>g.bounds(2,2))
        con.code='connection_working_boundary';return;
    end
end
con.q=q;con.kappa=kap;con.gear=repmat(sign(D),nt,1);
con.ds=hypot(diff(x),diff(y));con.success=true;con.code='connected';
end
