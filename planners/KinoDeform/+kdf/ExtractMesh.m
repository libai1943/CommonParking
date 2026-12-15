function [times,pose,states,clearance]=ExtractMesh(result)
assert(strcmp(result.planner,'KinoDeform')&&result.status.success&&result.solver.success);
mesh=result.diagnostics.mesh;
times=mesh.times(:);states=mesh.states;clearance=mesh.clearances(:);
assert(mesh.success&&numel(times)==400&&isequal(size(states),[400,5]));
assert(abs(times(1))<1e-12&&abs(times(end)-result.trajectory.t(end))<1e-9);
assert(max(abs(diff(times)-times(end)/399))<1e-10);
assert(numel(clearance)==400&&all(clearance>0));
pose=states(:,1:3);
end
