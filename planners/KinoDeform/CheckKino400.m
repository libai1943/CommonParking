function report=CheckKino400()
work=fileparts(mfilename('fullpath'));SetupCommonParking();addpath(work,'-begin');
assert(strcmpi(which('kdf.Plan'),fullfile(work,'+kdf','Plan.m')));
ccp.EnsureNative();cp.Budget('stop');example=cp.PlanningCase(LoadCase(1));
vehicle=example.vehicle;body=[vehicle.lw+vehicle.lf,vehicle.lr,vehicle.lb/2];
options=kdf.Config(vehicle);options.potentialRange=.5;
root=[0 0 .025 .3 .01];inputs=[.10 .02;-.02 -.02;.07 0];duration=[.37;.55;.29];other=[.73;.50];
height=body(3)+.3;polygons={[-4,height;5,height;5,height+.3;-4,height+.3]};
report=struct('n',options.constraintNodes,'branch_error',zeros(1,2),'gradient_norm',zeros(1,2));
for branch=1:2
 if branch==1,[grids,times]=kdf.MeshOptions(options,duration,other);
 else,[grids,times]=kdf.MeshOptions(options,other,duration);end
 assert(numel(times)==400&&abs(sum(grids{1}.meshWeights)+sum(grids{2}.meshWeights)-times(end))<1e-10);
 assert(max(abs(diff(times)-times(end)/399))<1e-10);
 grid=grids{branch};direction=3-2*branch;
 [states,~]=kdf.Rollout(root,inputs,duration,direction,vehicle,options.deformStep);
 target=states(end,:);
 [value,gradient]=kdf.Potential(root,inputs,duration,direction,target,vehicle,body,polygons,grid);
 assert(isfinite(value)&&value>0&&norm(gradient)>1e-6);
 measured=zeros(size(gradient));step=1e-6;basis=reshape(inputs',[],1);
 for column=1:numel(gradient)
  offset=zeros(size(gradient));offset(column)=step;
  plus=kdf.Potential(root,reshape(basis+offset,2,[])',duration,direction,target,vehicle,body,polygons,grid);
  minus=kdf.Potential(root,reshape(basis-offset,2,[])',duration,direction,target,vehicle,body,polygons,grid);
  measured(column)=(plus-minus)/(2*step);
 end
 report.branch_error(branch)=max(abs(gradient-measured));
 report.gradient_norm(branch)=norm(gradient);
 assert(report.branch_error(branch)<1e-5);
end
disp(report);
end
