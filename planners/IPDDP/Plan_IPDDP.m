function result=Plan_IPDDP(c)
% Infeasible primal-dual IPDDP; Pavlov et al. IEEE TCST 2021.
% Independent implementation of the recursion (cf. xapavlov/ipddp).
% Control coordinates = next v,phi. a and omega are their divided differences.
cp.Budget('check');
result=cp.EmptyResult('IPDDP',c.id,'trajectory');n=399;
o=triangle.Config();o.nodes=n+1;o.stretch=2.1;o.iter=450;o.pad=.025;o.tol=1e-5;
o.mu=.002;o.stage=.002;o.angle=.006;o.ra=.01;o.rw=.02;o.end=[30;30;20];
v=c.vehicle;g=c.task;
I=cp.InitialSearch(c,o.search);
if ~I.success,result.status.code='seed_failure';return;end
s=cp.OptimizationSeed(c,I,n+1);
o.target=[g.xf;g.yf;g.thetaf+2*pi*round((s.theta(end)-g.thetaf)/(2*pi))];
o.h=s.t(end)/n*o.stretch;o.wb=v.lw;
o.Z=zeros(5,2);o.Z(4,1)=1;o.Z(5,2)=1;
o.half=[v.v_forward;v.v_reverse;v.phimax;v.phimax;v.a_accel;v.a_brake;v.wmax;v.wmax];
o.W=diag([o.ra;o.rw])/o.h^2;
[ax,ay,A,B,cap]=bounds(s,c);
o.A=A;o.B=B;o.ax=ax;o.ay=ay;o.cap=cap-o.pad;
U=[s.v(2:end)'/o.stretch;s.phi(2:end)'];U(2,end)=U(2,end-1);U(1,end)=0;
x0=[g.x0;g.y0;g.theta0;0;0];Y=roll(x0,U,o);
[X,U,hist,ok,Y,S]=ip(Y,U,o);
result.diagnostics=struct('options',o,'initial',s,'history',hist,'last',X,'input',U,'slack',Y,'multipliers',S);
result.solver=struct('success',false,'optimality',hist(end,3),'barrier',hist(end,2));
if ~ok,result.status.code='residual_too_large';result.status.message='IPDDP did not attain the requested KKT tolerance.';return;end
[ok,gap]=parking.FootprintClearance(X(1:3,:)',c);
result.diagnostics.footprint=gap;
if ~ok,result.status.code='body_blocked';result.status.message='Padded vehicle not clear.';return;end
result.trajectory=struct('t',(0:n)'*o.h,'x',X(1,:)','y',X(2,:)','theta',X(3,:)','v',X(4,:)','phi',X(5,:)','a',[diff(X(4,:))'/o.h;0],'omega',[diff(X(5,:))'/o.h;0]);
result.status=struct('success',true,'code','solved','message','IPDDP residual and feasibility tests met.');result.solver.success=true;
end
function X=roll(x0,U,o)
d=o.h*U(1,1:end-1);
theta=[x0(3) x0(3) x0(3)+cumsum(d.*tan(U(2,1:end-1))/o.wb)];
X=[[x0(1) x0(1) x0(1)+cumsum(d.*cos(theta(2:end-1)))];[x0(2) x0(2) x0(2)+cumsum(d.*sin(theta(2:end-1)))];theta;[x0(4:5),U]];
end
function [ax,ay,A,B,cap]=bounds(s,c)
% A fixed separating halfspace per obstacle, chosen by largest SAT gap
% of the shared seed. All four vehicle corners constrained independently.
v=c.vehicle;L=v.lw+v.lf;R=v.lr;b=v.lb/2;
T=cos(s.theta(1:end-1));S=sin(s.theta(1:end-1));n=numel(T);
x=s.x(1:n)+(L-R)/2*T;y=s.y(1:n)+(L-R)/2*S;
p=parking.PolygonData(c);ax=[];ay=[];A=[];B=[];cap=[];
for j=1:p.count
 P=p.vertices{j};D=P([2:end 1],:)-P;
 ni=[-D(:,2) D(:,1)];ni=ni./hypot(ni(:,1),ni(:,2));
 nx=[repmat(ni(:,1)',n,1) T -S];ny=[repmat(ni(:,2)',n,1) S T];nx=[nx -nx];ny=[ny -ny];
 mid=x.*nx+y.*ny;r=(L+R)/2*abs(T.*nx+S.*ny)+b*abs(-S.*nx+T.*ny);
 low=inf(size(r));
 for k=1:size(P,1),low=min(low,P(k,1)*nx+P(k,2)*ny);end
 [gap,i]=max(low-mid-r,[],2);assert(all(gap>0));
 a=(1:n)'+(i-1)*n;u=nx(a)';w=ny(a)';
 ax=[ax;ones(4,1)*u];ay=[ay;ones(4,1)*w];cap=[cap;ones(4,1)*low(a)'];
 A=[A;[L;L;-R;-R]*u+[b;-b;-b;b]*w];B=[B;[L;L;-R;-R]*w-[b;-b;-b;b]*u];
end
end
function [cost,C,F]=measures(X,U,o)
Q=X(:,1:end-1);e=Q(1:2,:)-o.target(1:2);f=X(1:3,end)-o.target;
F=o.end'*sqrt(f.^2+[.01;.01;.0001]);
cost=F+o.stage*sum(sqrt(e.^2+.01),'all')+o.angle*sum(Q(5,:).^2)+sum((U-Q(4:5,:)).*(o.W*(U-Q(4:5,:))),'all');
d=(U-Q(4:5,:))/o.h;
C=[[U(1,:);-U(1,:);U(2,:);-U(2,:);d(1,:);-d(1,:);d(2,:);-d(2,:)]-o.half;
 o.ax.*Q(1,:)+o.ay.*Q(2,:)+o.A.*cos(Q(3,:))+o.B.*sin(Q(3,:))-o.cap];C(5:8,:)=o.h*C(5:8,:);
end
function [X,U,H,ok,Y,S]=ip(X,U,o)
[J,C]=measures(X,U,o);[m,n]=size(C);mu=o.mu;tol=o.tol;
Y=max(.03,-C);S=.02*ones(size(Y));H=[];ok=false;reg=0;
F=[J-mu*sum(log(Y),'all');sum(abs(C+Y),'all')];
b=[1,0;-1,0;0,1;0,-1];Cu=[b;b;zeros(m-8,2)];
Cx=zeros(m,5);Cx(5:8,4:5)=-b;
V=zeros(2,n);G=zeros(2,5,n);dy=zeros(m,n);dyx=zeros(m,5,n);ds=dy;dsx=dyx;
W=2*o.W;Q=zeros(5);Q(4:5,4:5)=W;Q(5,5)=Q(5,5)+2*o.angle;
E=zeros(5,2);E(4:5,:)=-W;
A=eye(5);A(4:5,4:5)=0;h=o.h;L=o.wb;
for iter=1:o.iter
 cp.Budget('check');
 rd=S.*Y-mu;rp=C+Y;Z=S./Y;R=Z.*rp-rd./Y;
 err=max([max(abs(rd),[],'all') max(abs(rp),[],'all')]);bad=false;
 v=X(1:3,end)-o.target;sm=[.01;.01;.0001];
 vx=[o.end.*v./sqrt(v.^2+sm);0;0];xx=diag([o.end.*sm./(v.^2+sm).^1.5;0;0]);
 for i=n:-1:1
  t=X(3,i);u=X(4,i);p=X(5,i);C0=cos(t);S0=sin(t);k=tan(p);dk=(1+k*k)/L;
  A(1,3)=-h*u*S0;A(2,3)=h*u*C0;A(1:3,4)=h*[C0;S0;k/L];A(3,5)=h*u*dk;
  B=o.Z;
  Cx(9:end,1)=o.ax(:,i);Cx(9:end,2)=o.ay(:,i);Cx(9:end,3)=-o.A(:,i)*S0+o.B(:,i)*C0;
  T=Q;e=X(1:2,i)-o.target(1:2);
  T(1,1)=o.stage*.01/(e(1)^2+.01)^1.5;T(2,2)=o.stage*.01/(e(2)^2+.01)^1.5;
  T(3,3)=-h*u*(C0*vx(1)+S0*vx(2))-S(9:end,i)'*(o.A(:,i)*C0+o.B(:,i)*S0);
  T(3,4)=h*(-S0*vx(1)+C0*vx(2));T(4,3)=T(3,4);
  T(4,5)=h*dk*vx(3);T(5,4)=T(4,5);T(5,5)=T(5,5)+2*h*dk*k*u*vx(3);
  z=Z(:,i);sl=S(:,i)+R(:,i);
  du=W*(U(:,i)-X(4:5,i));
  gx=[o.stage*e./sqrt(e.^2+.01);0;-du(1);-du(2)+2*o.angle*p]+A'*vx+Cx'*sl;
  gu=du+B'*vx+Cu'*sl;
  Mx=T+A'*xx*A+Cx'*(z.*Cx);Mu=W+B'*xx*B+Cu'*(z.*Cu);N=E+A'*xx*B+Cx'*(z.*Cu);
  % Last next speed is identically zero, so it has no free gradient.
  if i==n,gu(1)=0;N(:,1)=0;Mu(1,:)=[1 0];Mu(2,1)=0;end
  err=max(err,max(abs(gu)));
  [D,flag]=chol(Mu+(1.6^reg-1)*.025*eye(2));
  if flag,bad=true;break;end
  K=-D\(D'\[gu,N']);d=K(:,1);K=K(:,2:end);
  V(:,i)=d;G(:,:,i)=K;
  dy(:,i)=-rp(:,i)-Cu*d;dyx(:,:,i)=-Cx-Cu*K;
  ds(:,i)=R(:,i)+z.*(Cu*d);dsx(:,:,i)=z.*(Cx+Cu*K);
  vx=gx+K'*(gu+Mu*d)+N*d;
  xx=Mx+K'*N'+N*K+K'*Mu*K;xx=(xx+xx')/2;
 end
 H(end+1,:)=[J mu err reg bad 0 max(C,[],'all')];
 if bad,reg=reg+1;if reg>38,break;end;continue;end
 if max(err,mu)<=tol&&max(C,[],'all')<=1e-7,ok=true;break;end
 if err<=.2*mu
  mu=max(tol/10,min(.2*mu,mu^1.2));reg=0;F=[J-mu*sum(log(Y),'all');sum(abs(rp),'all')];continue
 end
 tau=max(.99,1-mu);accepted=false;
 for j=0:16
  step=2^-j;Y1=Y;S1=S;U1=U;X1=X;bad=false;
  for i=1:n
   dx=X1(:,i)-X(:,i);
   yi=Y(:,i)+step*dy(:,i)+dyx(:,:,i)*dx;
   si=S(:,i)+step*ds(:,i)+dsx(:,:,i)*dx;
   if any(yi<(1-tau)*Y(:,i))||any(si<(1-tau)*S(:,i)),bad=true;break;end
   Y1(:,i)=yi;S1(:,i)=si;U1(:,i)=U(:,i)+step*V(:,i)+G(:,:,i)*dx;
   if i==n,U1(1,i)=0;end
   zz=X1(:,i);X1(:,i+1)=[zz(1:3)+h*zz(4)*[cos(zz(3));sin(zz(3));tan(zz(5))/L];U1(:,i)];
  end
  if bad,continue;end
  [J1,C1]=measures(X1,U1,o);
  m1=[J1-mu*sum(log(Y1),'all');sum(abs(C1+Y1),'all')];
  if any(~isfinite(m1))||any(all(m1>=F,1)),continue;end
  F=[F(:,~all(m1<=F,1)) m1];
  J=J1;C=C1;Y=Y1;S=S1;U=U1;X=X1;
  reg=max(0,reg-(j<=3));H(end,end-1)=step;accepted=true;break;
 end
 if ~accepted,reg=reg+1;if reg>38,break;end;end
 if mod(iter,30)==0,fprintf('iteration %d, error %.6g, mu %.5g, reg %d\n',iter,err,mu,reg);end
end
end

