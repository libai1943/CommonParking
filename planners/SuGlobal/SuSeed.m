function [q,report]=SuSeed(c,raw,N)
% Su et al., Control Engineering Practice 163 (2025) 106423, Sec. 2.2.
% Split the common hybrid A* search result at reversals. The single global
% OCP, initialized from the two QPs below, is on 400 equal-time nodes.
P=raw.primitives;P=P(abs(P(:,1))>1e-10,:);sg=sign(P(:,1));
cuts=[1;find(diff(sg)~=0)+1;size(P,1)+1];sarc=[0;cumsum(abs(P(:,1)))];
L=diff(sarc(cuts));g=sg(cuts(1:end-1));K=numel(L);v=c.vehicle;
start=[c.task.x0,c.task.y0,c.task.theta0];
curves=cell(K,1);segments=cell(K,1);dur=zeros(K,1);flags=zeros(K,1);
for r=1:K
    % Quadratic proximity and second-difference cost. Fixed endpoints
    % make this a banded SPD system in the free coordinates.
    s=linspace(0,L(r),max(6,ceil(L(r)/.05)+1))';
    rawPose=cp.ArcPose(start,P,s+sarc(cuts(r)));
    n=numel(s);D=diff(speye(n),2,1);H=speye(n)+2*(D'*D);
    xy=rawPose(:,1:2);idx=2:n-1;
    xy(idx,:)=H(idx,idx)\(xy(idx,:)-H(idx,[1,n])*xy([1,n],:));
    m=[0;cumsum(hypot(diff(xy(:,1)),diff(xy(:,2))))];
    theta=atan2(g(r)*gradient(xy(:,2)),g(r)*gradient(xy(:,1)));
    theta=unwrap(theta);theta=theta+2*pi*round((rawPose(1,3)-theta(1))/(2*pi));
    theta([1 end])=rawPose([1 end],3);
    kap=gradient(theta)./gradient(m)/g(r);
    phi=atan(v.lw*kap);
    curves{r}=struct('s',m,'z',[xy,theta,phi]);
    vmax=v.v_forward;if g(r)<0,vmax=v.v_reverse;end
    [segments{r},dur(r),flags(r)]=speedQP(m(end),vmax,min(v.a_accel,v.a_brake));
    assert(flags(r)>0,'SuGlobal:SpeedQP','The speed QP failed in gear run %d.',r);
end
edges=[0;cumsum(dur)];t=linspace(0,edges(end),N)';z=zeros(N,4);vel=zeros(N,1);a=vel;
for r=1:K
    ix=t>=edges(r)&t<edges(r+1);if r==K,ix(end)=true;end
    tt=t(ix)-edges(r);C=segments{r};k=min(size(C,1),floor(tt/.4)+1);u=tt-.4*(k-1);
    B=curves{r};
    m=sum(C(k,:).*u.^(0:5),2);
    vel(ix)=g(r)*sum(C(k,2:6).*(1:5).*u.^(0:4),2);
    a(ix)=g(r)*sum(C(k,3:6).*((1:4).*(2:5)).*u.^(0:3),2);
    z(ix,:)=interp1(B.s,B.z,min(max(m,0),B.s(end)),'spline');
end
vel([1 end])=0;z(1,4)=0;
q=struct('t',t,'x',z(:,1),'y',z(:,2),'theta',z(:,3),'v',vel,'phi',z(:,4),'a',a,'omega',[diff(z(:,4))./diff(t);0]);
report=struct('gears',g,'durations',dur,'speed_qp_flags',flags,'coefficients',{segments},'timestep',.4,'path_quadratic_weight',2,'speed_weights',[1 1]);
end
function [C,tf,flag]=speedQP(L,vm,am)
% Quintic polynomial in physical seconds; quintic Hermite coordinates are
% position, speed, acceleration at both ends, with shared junction values.
h=.4;n=ceil(1.3*(vm/am+L/vm)/h);tf=n*h;
A=[1 0 0 0 0 0;0 1 0 0 0 0;0 0 2 0 0 0;h.^(0:5);0 (1:5).*h.^(0:4);0 0 (1:4).*(2:5).*h.^(0:3)];
B=A\eye(6);G=zeros(6,6);
for d=2:3
    for i=d:5
        for k=d:5
            G(i+1,k+1)=G(i+1,k+1)+factorial(i)/factorial(i-d)*factorial(k)/factorial(k-d)*h^(i+k-2*d+1)/(i+k-2*d+1);
        end
    end
end
J=B'*G*B;J=.5*(J+J');
R=3*(n+1);H=zeros(R);u=(.1:.1:.3)';
V=[zeros(numel(u),1),(1:5).*u.^(0:4)]*B;
Acc=[zeros(numel(u),2),(1:4).*(2:5).*u.^(0:3)]*B;
D=[V;-V;Acc;-Acc];k=size(D,1);
M=zeros(k*n,R);b=repmat(kron([vm;0;am;am],ones(numel(u),1)),n,1);
for i=1:n
    z=3*(i-1)+(1:6);H(z,z)=H(z,z)+J;M((i-1)*k+(1:k),z)=D;
end
lo=repmat([0;0;-am],n+1,1);hi=repmat([L;vm;am],n+1,1);
lo([1:3,end-2:end])=[0;0;0;L;0;0];hi([1:3,end-2:end])=lo([1:3,end-2:end]);
op=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-8,'MaxIterations',220);
[x,~,flag]=quadprog(H,zeros(R,1),M,b,[],[],lo,hi,[],op);
C=zeros(n,6);if flag<=0,return;end
for i=1:n,C(i,:)=(B*x(3*(i-1)+(1:6)))';end
end
