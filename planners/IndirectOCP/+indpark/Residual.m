function [r,J]=Residual(z,ctx)
% Implicit midpoint for Hamiltonian flow, trapezoidal obstacle quadrature
% on the 400 actual equitime configurations, including both endpoints.
cp.Budget('check');
N=ctx.options.nodes;h=1/(N-1);Y=reshape(z(1:end-1),10,N);T=exp(z(end));mid=(Y(:,1:end-1)+Y(:,2:end))/2;
alpha=0;
if strcmp(ctx.mode,'obstacle'),alpha=1;elseif strcmp(ctx.mode,'blend'),alpha=ctx.blend;end
phys=ctx;phys.mode='tracking';phys.options.trackWeights=(1-alpha)*ctx.options.trackWeights;
[f,D,H,HG]=indpark.Kernel(mid,phys,ctx.reference);
if alpha>0
 if nargout>1,[E,G,B]=indpark.Penalty(Y(1:3,:),ctx);else,[E,G]=indpark.Penalty(Y(1:3,:),ctx);end
 f(6:8,:)=f(6:8,:)-.5*alpha*(G(:,1:end-1)+G(:,2:end));
 H=H+.5*alpha*(E(1:end-1)+E(2:end));
end
dyn=diff(Y,1,2)-h*T*f;
b=[Y(1:4,1)-ctx.start;Y(1:4,end)-ctx.goal;Y(10,1);Y(10,end)];r=[dyn(:);b;ctx.options.timeWeight+mean(H)];
if nargout<2,return;end
neq=numel(z);grad=zeros(10,N);grad(:,1:end-1)=.5*h*HG;grad(:,2:end)=grad(:,2:end)+.5*h*HG;
L=-eye(10)-.5*h*T*D;R=eye(10)-.5*h*T*D;
if alpha>0
 L(6:8,1:3,:)=L(6:8,1:3,:)+.5*h*T*alpha*B(:,:,1:end-1);
 R(6:8,1:3,:)=R(6:8,1:3,:)+.5*h*T*alpha*B(:,:,2:end);
 grad(1:3,:)=grad(1:3,:)+h*alpha*G.*[.5 ones(1,N-2) .5];
end
persistent cachedN I C
if isempty(cachedN)||cachedN~=N
 [rr,cc]=ndgrid(1:10,1:10);shift=10*(0:N-2);rr=rr(:)+shift;cc=cc(:)+shift;
 I=[rr(:);rr(:);(1:10*(N-1)+10)';repmat(neq,10*N,1)];
 C=[cc(:);cc(:)+10;repmat(neq,10*(N-1),1);[1:4,10*(N-1)+(1:4),10,10*N]';(1:10*N)'];cachedN=N;
end
J=sparse(I,C,[L(:);R(:);-h*T*f(:);ones(10,1);grad(:)],neq,neq);
end
