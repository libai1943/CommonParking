function o=Config()
% Algorithm 1 with the three-circle vertex heuristic of Remark 2.
o=struct('maximumSeconds',180,'outputSpacing',.05,'angleMergeTolerance',1e-10);
o=cp.Tune('BicchiTangents',o);
o=cp.ApplyBudget(o);
end
