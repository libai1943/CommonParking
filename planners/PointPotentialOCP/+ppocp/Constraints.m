function [ineq,eq,GI,GE]=Constraints(z,ctx)
if ~isfield(ctx,'skipBudgetCheck')||~ctx.skipBudgetCheck,cp.Budget('check');end
N=numel(ctx.grid);q=reshape(z(1:end-1),5,N);T=z(end);h=T*diff(ctx.grid);[f,A]=ppocp.Model(q,ctx.vehicle.lw);
qm=(q(:,1:end-1)+q(:,2:end))/2;qm(1:3,:)=qm(1:3,:)+(f(:,1:end-1)-f(:,2:end)).*h/8;[fm,Am]=ppocp.Model(qm,ctx.vehicle.lw);
eq=diff(q(1:3,:),1,2)-(f(:,1:end-1)+4*fm+f(:,2:end)).*h/6;eq=eq(:);
d=diff(q(4:5,:),1,2);lim=[ctx.vehicle.amax;ctx.vehicle.wmax];rate=[d-lim.*h;-d-lim.*h];envelope=ctx.vehicle;if isfield(ctx,'collisionMargin'),m=ctx.collisionMargin;envelope.lf=envelope.lf+m;envelope.lr=envelope.lr+m;envelope.lb=envelope.lb+2*m;end;
if isfield(ctx,'constraintForm')&&strcmp(ctx.constraintForm,'signed_max'),[p,g]=ppocp.SignedPotential(q(1:3,:),ctx.points,envelope);else,[p,g]=ppocp.Potential(q(1:3,:),ctx.points,envelope);end;ineq=[rate(:);p(:)];
if nargout<3,return;end
% Same Hermite-Simpson Jacobian, evaluated by page and assembled once.
M=N-1;E=[eye(3),zeros(3,2)];H=reshape(h,1,1,M);ds=diff(ctx.grid);
U=A(:,:,1:M);V=A(:,:,2:N);
Q0=.5*eye(5)+H/8.*cat(1,U,zeros(2,5,M));Q1=.5*eye(5)-H/8.*cat(1,V,zeros(2,5,M));
g0=-E-H/6.*(U+4*pagemtimes(Am,Q0));g1=E-H/6.*(V+4*pagemtimes(Am,Q1));
gt=-ds/6.*(f(:,1:M)+4*fm+f(:,2:N))-h/6.*4.*reshape(pagemtimes(Am(:,1:3,:),reshape(ds/8.*(f(:,1:M)-f(:,2:N)),3,1,M)),3,M);
eqrows=[(1:10)'+5*(0:M-1);numel(z)*ones(1,M)];eqcols=(1:3)'+3*(0:M-1);
eqval=reshape(permute(cat(2,g0,g1,reshape(gt,3,1,M)),[2 1 3]),33,M);
GE=sparse(repmat(eqrows,3,1),repelem(eqcols,11,1),eqval,numel(z),3*M);
rr=(1:4)'+4*(0:M-1);rateids=(4:5)'+5*(0:M-1);rateids=[rateids;rateids];
ir=[rateids;rateids+5;numel(z)*ones(4,M)];ic=repmat(rr,3,1);
iv=[repmat([-1;-1;1;1;1;1;-1;-1],1,M);-[lim;lim].*ds];
pr=(1:3)'+5*(0:N-1);pc=repmat(4*M+(1:N),3,1);
GI=sparse([ir(:);pr(:)],[ic(:);pc(:)],[iv(:);g(:)],numel(z),4*M+N);
end
