function [q,solver,native]=Solve(c,initial,alpha,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=o.intervals;v=c.vehicle;polygons=parking.PolygonData(c);
[supports,seedGap]=vpf.FrameSupports(initial,v,alpha,polygons);
names={'N','lw','vmax','amax','phimax','wmax','jerkmax','alpha','min_time','max_time'};
values=[N,v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.jerkLimit,alpha,o.minimumTime,o.maximumTime];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d.support_guard=o.supportGuard;d.n_support=size(supports,1);
d=cp.NlpColumns(d,'knot normal_x normal_y lower',supports);
d.bx=cp.NlpArray([v.lw+v.lf,v.lw+v.lf,-v.lr,-v.lr]);
d.body_y=cp.NlpArray(v.lb/2*[1 -1 -1 1]);
t=c.task;d.boundary=cp.NlpArray([t.x0 t.y0 t.theta0 t.xf t.yf t.thetaf]);
start=struct('h',initial.t(end)/N);
for key={'x','y','theta','v'}
    name=key{1};start.(name)=cp.NlpArray(initial.(name),0);
end
for key={'a','phi'}
    name=key{1};z=initial.(name);start.(name)=cp.NlpArray(z(1:N),0);
end
out=struct('cost','h cost','states','x y theta v','controls','a phi');
opt=struct('tol',o.solverTolerance,'acceptable_tol',o.solverTolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
opt.print_level=5;opt.bound_relax_factor=0;
[process,log]=cp.RunNlp('VPF','model',folder,d,start,opt,out,2*o.maxCpuSeconds+30);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder,'alpha',alpha);q=[];native=struct();
solver.seed_gap=seedGap;solver.frame_supports=size(supports,1);
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
if ~all(cellfun(@(name)isfile(fullfile(folder,name)),{'states.txt','controls.txt','cost.txt'})),solver.success=false;return;end
z=readmatrix(fullfile(folder,'states.txt'),'FileType','text');u=readmatrix(fullfile(folder,'controls.txt'),'FileType','text');cost=readmatrix(fullfile(folder,'cost.txt'),'FileType','text');
if ~isequal(size(z),[N+1 4])||~isequal(size(u),[N 2])||numel(cost)~=2|| ...
 ~isreal(z)||~isreal(u)||~isreal(cost)||any(~isfinite([z(:);u(:);cost(:)]))||cost(1)<=0
 solver.success=false;solver.message='Invalid native state/control/time output.';return;
end
h=cost(1);check=vpf.Check(c,z,u,h,alpha,o);
frames=vpf.Frames(z(:,1:3),v,alpha);
indices=supports(:,1)+1;
check.minimum_support_gap=min(frames(indices,:,1).*supports(:,2)+frames(indices,:,2).*supports(:,3)-supports(:,4),[],'all');
check.success=check.success&&check.minimum_support_gap>=o.supportGuard-o.feasibilityTolerance&&check.minimum_segment_score>=o.segmentThreshold;
solver.objective=cost(2);solver.check=check;solver.success=solver.success&&check.success;
if ~check.success,solver.message=[solver.message newline 'VPF independent trajectory or support validation failed.'];end
q=struct('t',(0:N)'*h,'x',z(:,1),'y',z(:,2),'theta',unwrap(z(:,3)),'v',z(:,4),'a',[u(:,1);u(end,1)], ...
 'phi',[u(:,2);u(end,2)],'omega',[diff(u(:,2))/h;0;0]);
native=struct('states',z,'controls',u,'h',h,'alpha',alpha,'check',check);
end
