function [times,pose,states]=ExtractMesh(result)
assert(strcmp(result.planner,'VPF')&&result.status.success&&result.solver.success);
native=result.diagnostics.native;
states=native.states;
assert(result.diagnostics.options.intervals==399&&isequal(size(states),[400,4]));
assert(isfinite(native.h)&&native.h>0&&all(isfinite(states),'all'));
times=(0:399)'*native.h;
pose=states(:,1:3);
assert(max(abs(times-result.trajectory.t(:)))<1e-10);
end
