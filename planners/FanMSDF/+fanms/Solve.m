function [q,solver,native]=Solve(c,z,u,h,U,W,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=o.intervals;v=c.vehicle;
names={'N','U','W','lw','vmax','amax','phimax','wmax','margin','band','turn','min_time','max_time','time_weight','acceleration_weight','steer_weight'};
values=[N,size(U,1),size(W,1),v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.margin,o.band,o.turn,o.minimumTime,o.maximumTime,o.timeWeight,o.accelerationWeight,o.steerWeight];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d=cp.NlpColumns(d,'t1 k1 tx1 ty1 nx1 ny1 lo1 hi1 b1',U);
d=cp.NlpColumns(d,'t2 k2 l2 tx2 ty2 nx2 ny2 b2 ox2 oy2 so2',W);
d=cp.NlpColumns(d,'x0 y0 th0',z(:,1:3),0);
d=cp.NlpColumns(d,'bx body_y',[v.lw+v.lf,-v.lr,-v.lr,v.lw+v.lf;v.lb/2*[1 1 -1 -1]]');
t=c.task;d.boundary=cp.NlpArray([t.x0 t.y0 t.theta0 t.xf t.yf z(end,3)]);
start=cp.NlpColumns(struct(),'x y theta v phi',z,0);
start=cp.NlpColumns(start,'a omega',u,0);
out=struct('cost','h cost','states','x y theta v phi','controls','a omega');
start.tf=N*h;
opt=struct('tol',o.solverTolerance,'acceptable_tol',o.solverTolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
opt.print_level=5;opt.bound_relax_factor=0;
opt.acceptable_tol=1e-4;
[process,log]=cp.RunNlp('FanMSDF','model',folder,d,start,opt,out,95);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log);q=[];native=struct();
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
if ~all(cellfun(@(name)isfile(fullfile(folder,name)),{'states.txt','controls.txt','cost.txt'})),solver.success=false;return;end
seed=z;z=readmatrix(fullfile(folder,'states.txt'),'FileType','text');u=readmatrix(fullfile(folder,'controls.txt'),'FileType','text');cost=readmatrix(fullfile(folder,'cost.txt'),'FileType','text');
if ~isequal(size(z),[N+1 5])||~isequal(size(u),[N 2])||numel(cost)~=2|| ...
 ~isreal(z)||~isreal(u)||~isreal(cost)||any(~isfinite([z(:);u(:);cost(:)]))||cost(1)<=0
 solver.success=false;solver.message='Invalid native state/control/time output.';return;
end
h=cost(1);check=fanms.Check(c,z,u,h,U,W,o,seed);solver.objective=cost(2);solver.check=check;solver.success=solver.success&&check.success;
q=struct('t',(0:N)'*h,'x',z(:,1),'y',z(:,2),'theta',unwrap(z(:,3)),'v',z(:,4),'phi',z(:,5),'a',[u(:,1);u(end,1)],'omega',[u(:,2);u(end,2)]);
native=struct('states',z,'controls',u,'h',h,'check',check);
end
