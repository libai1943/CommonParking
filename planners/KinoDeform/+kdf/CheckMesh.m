function report=CheckMesh(branches,vehicle,body,polygons,options)
[grids,times]=kdf.MeshOptions(options,branches.durations{1},branches.durations{2});
samples=cell(2,1);
for branch=1:2
 direction=3-2*branch;
 controls=branches.inputs{branch};
 duration=branches.durations{branch};
 [states,time]=kdf.Rollout(branches.roots(branch,:),controls,duration,direction,vehicle,options.deformStep);
 samples{branch}=kdf.MeshStates(states,time,controls,duration,direction,vehicle,grids{branch});
end
poses=[samples{1};flipud(samples{2})];
gap=cc_steer_mex('clearance',poses(:,1:3),body,polygons,1);
ok=size(poses,1)==options.constraintNodes&&all(isfinite(poses),'all')&&all(gap>options.margin);
report=struct('success',ok,'times',times,'states',poses,'clearances',gap,'min_clearance',min(gap), ...
 'branch_counts',[size(samples{1},1),size(samples{2},1)],'quadrature_sum',sum(grids{1}.meshWeights)+sum(grids{2}.meshWeights));
end
