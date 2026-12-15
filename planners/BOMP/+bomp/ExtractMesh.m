function [times,pose,states]=ExtractMesh(result)
assert(strcmp(result.planner,'BOMP')&&result.status.success&&result.solver.success);
native=result.diagnostics.native;
count=result.diagnostics.options.constraintNodes;basisCount=numel(native.nodes);
assert(count==400&&isequal(size(native.states_controls),[basisCount,6]));
assert(isfinite(native.tf)&&native.tf>0);
[nodes,~,~,weights]=cp.LegendreLobatto(basisCount);
assert(max(abs(nodes(:)-native.nodes(:)))<1e-12);
basis=cp.BarycentricInterpolate(native.nodes,weights,eye(basisCount),linspace(-1,1,count)');
states=basis*native.states_controls;
assert(all(isfinite(states),'all'));
times=linspace(0,native.tf,count)';
pose=states(:,1:3);
end
