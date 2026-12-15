function B=Basis(s,L,degree,order)
% Same polynomial space, in a well-conditioned shifted Legendre coordinate basis.
% Physical derivatives are exact; objectives and endpoint equalities are unchanged.
cp.Budget('check');u=2*s(:)/L-1;n=numel(u);D=zeros(n,degree+1,order+1);D(:,1,1)=1;
if degree>=1,D(:,2,1)=u;if order>=1,D(:,2,2)=1;end;end
for k=1:degree-1
 for r=0:order
  extra=0;if r>0,extra=r*D(:,k+1,r);end
  D(:,k+2,r+1)=((2*k+1)*(u.*D(:,k+1,r+1)+extra)-k*D(:,k,r+1))/(k+1);
 end
end
B=D(:,:,order+1)*(2/L)^order;
end
