function result=Plan(c)
cp.Budget('check');
o=indpark.Config();result=cp.EmptyResult('IndirectOCP',c.id,'trajectory');[z,ctx,raw]=indpark.Initialize(c,o);result.diagnostics=struct('options',o,'search',raw);result.solver=struct('success',false,'stages',{{}});
if ~raw.success,result.status.code='initial_search_failed';result.status.message='Hybrid A* did not produce an initial path.';return;end
[z,info]=indpark.Solve(z,ctx);retain(z,ctx,info);result.solver.stages{end+1}=info;success=info.success;code='tracking_ocp_failed';
if success
 [z,ctx,records,success]=indpark.ObstacleContinuation(z,ctx);result.solver.stages=[result.solver.stages,records];code='obstacle_continuation_failed';
end
if success
 [z,ctx,records,success]=indpark.Regularize(z,ctx);result.solver.stages=[result.solver.stages,records];code='regularization_failed';
end
[result.trajectory,result.diagnostics.native]=indpark.Output(z,ctx);result.diagnostics.final_regularization=ctx.mu;
if isfield(ctx,'blend'),result.diagnostics.final_obstacle_blend=ctx.blend;else,result.diagnostics.final_obstacle_blend=0;end
if ~success,result.status.code=code;result.status.message='The canonical boundary-value equations did not converge through every required stage.';return;end
result.solver.success=true;result.status=struct('success',true,'code','solved','message','The 400-node canonical boundary-value equations converged for the full obstacle objective.');
 function retain(z,ctx,info)
  saved=result;[saved.trajectory,saved.diagnostics.native]=indpark.Output(z,ctx);saved.solver=info;
  saved.status=struct('success',false,'code','native_continuation_candidate','message','Computed canonical solution retained before continuation.');cp.Incumbent('set',saved);
 end

end
