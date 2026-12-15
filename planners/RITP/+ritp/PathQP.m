function [coeff,solver,problem]=PathQP(reference,gear,e,o)
% Exactly the same equality-constrained weighted least-squares QP.
% QR in the equality null space avoids squaring a short phase's condition number.
cp.Budget('check');origin=reference(1,1:2);local=reference(:,1:2)-origin;
S=[0;cumsum(hypot(diff(reference(:,1)),diff(reference(:,2))))];L=S(end);
if isfield(o,'phaseNodes'),M=o.phaseNodes;else,M=o.constraintNodes;end
fraction=linspace(0,1,M)';
s=L*(10*fraction.^3-15*fraction.^4+6*fraction.^5);
costS=linspace(0,L,max(o.minimumSamples,round(o.samplesPerMetre*L)))';
B=ritp.Basis(S,L,o.degree,0);D=ritp.Basis(costS,L,o.degree,1);DD=ritp.Basis(costS,L,o.degree,2);
ends=ritp.Basis([0;L],L,o.degree,0);tangent=ritp.Basis([0;L],L,o.degree,1);heading=reference([1 end],3);
E=[ends;tangent];target=[local([1 end],:);gear*[cos(heading),sin(heading)]];
scale=sqrt(sum(E.^2,2));En=E./scale;bn=target./scale;
particular=En\bn;Z=null(En);
A=[sqrt(o.pathWeights(1))*sqrt(e).*B;sqrt(o.pathWeights(2))*D;sqrt(o.pathWeights(3))*DD];
b=[sqrt(o.pathWeights(1))*sqrt(e).*local;zeros(size(D,1)+size(DD,1),2)];
if isempty(Z),localCoeff=particular;else,localCoeff=particular+Z*((A*Z)\(b-A*particular));end
eq=max(abs(E*localCoeff-target),[],'all');residual=A*localCoeff-b;
projected=norm((A*Z)'*residual,'fro')/max(1,norm(A*Z,'fro')*norm(residual,'fro'));
success=all(isfinite(localCoeff),'all')&&eq<=o.feasibilityTolerance&&projected<1e-7;
coeff=localCoeff;coeff(1,:)=coeff(1,:)+origin;
solver=struct('success',success,'exitflag',double(success),'backend','equality-nullspace QR, equivalent convex QP', ...
 'equality_residual',eq,'inequality_residual',0,'relative_projected_stationarity',projected,'objective',sum(residual.^2,'all'));
problem=struct('S',S,'L',L,'s',s,'weights',e,'least_squares_A',A,'least_squares_b',b, ...
 'endpoint_A',E,'endpoint_b_local',target,'origin',origin,'local_coefficients',localCoeff);
end
