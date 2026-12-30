function [q,solver,native]=Solve(c,reference,data,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=o.nodes;v=c.vehicle;E=data.ego_planes;O=data.obstacle_planes;
names={'N','NE','NO','lw','vmax','amax','phimax','wmax','hmin','hmax','wa','ww'};
values=[N,size(E,1),size(O,1),v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.minimumStep,o.maximumStep,o.accelerationWeight,o.steeringRateWeight];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d=cp.NlpColumns(d,'ei ex ey ea eb ec',E);
d=cp.NlpColumns(d,'oi ox oy oa ob oc',O);
d=cp.NlpColumns(d,'rx ry rt dr da',[reference.x reference.y reference.theta data.position_radius data.angle_radius]);
t=c.task;d.boundary=cp.NlpArray([t.x0;t.y0;t.theta0;t.xf;t.yf;t.thetaf]);
start=struct();
for key={'x','y','theta','v','phi','a','omega'}
    name=key{1};start.(name)=cp.NlpArray(reference.(name));
end
start.h=cp.NlpArray(max(o.minimumStep,min(o.maximumStep,diff(reference.t))));
out=struct('cost','cost','states','x y theta v phi a omega','steps','h');
opt=struct('tol',o.solverTolerance,'acceptable_tol',o.solverTolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
[process,log]=cp.RunNlp('AnytimePSRO','model',folder,d,start,opt,out,2*o.maxCpuSeconds+30);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);q=[];native=struct();
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
if ~all(cellfun(@(name)isfile(fullfile(folder,name)),{'states.txt','steps.txt','cost.txt'})),solver.success=false;return;end
z=readmatrix(fullfile(folder,'states.txt'),'FileType','text');h=readmatrix(fullfile(folder,'steps.txt'),'FileType','text');cost=readmatrix(fullfile(folder,'cost.txt'),'FileType','text');
if ~isequal(size(z),[N 7])||~isequal(size(h),[N-1 1])||~isscalar(cost)||~isreal(z)||~isreal(h)||~isreal(cost)||any(~isfinite([z(:);h;cost]))||any(h<=0)
 solver.success=false;solver.message='Invalid native state/control/time output.';return;
end
q=struct('t',[0;cumsum(h)],'x',z(:,1),'y',z(:,2),'theta',z(:,3),'v',z(:,4),'phi',z(:,5),'a',z(:,6),'omega',z(:,7));
check=psro.Check(c,q,h,data,reference,o);solver.check=check;solver.objective=cost;solver.success=solver.success&&check.success;
native=struct('trajectory',q,'steps',h,'constraints',data,'reference',reference,'check',check);
end
