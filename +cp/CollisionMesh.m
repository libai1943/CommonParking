function mesh=CollisionMesh(blocks,durations,clockKind)
counts=cellfun(@(block)size(block,1),blocks(:));
durations=durations(:);
assert(all(counts>1)&&numel(counts)==numel(durations)&&all(durations>0));
offsets=[0;cumsum(counts-1)];
poses=zeros(offsets(end)+1,3);
times=zeros(size(poses,1),1);
for phase=1:numel(blocks)
    current=blocks{phase};
    indices=offsets(phase)+(1:counts(phase));
    if phase>1
        mismatch=current(1,:)-poses(indices(1),:);
        assert(norm(mismatch(1:2))<1e-5&&abs(atan2(sin(mismatch(3)),cos(mismatch(3))))<1e-5, ...
             'Collision mesh is discontinuous at a gear change.');
        current(1,:)=poses(indices(1),:);
    end
    poses(indices,:)=current;
    times(indices)=times(indices(1))+linspace(0,durations(phase),counts(phase))';
end
assert(size(poses,1)==400&&all(isfinite(poses),'all')&&all(diff(times)>0)&&max(abs(diff(times)-times(end)/399))<1e-10);
mesh=struct('t',times,'poses',poses,'phase_counts',counts,'phase_durations',durations, ...
    'clock_kind',clockKind,'phase_step_s',durations./(counts-1),'cusp_indices',offsets+1);
end
