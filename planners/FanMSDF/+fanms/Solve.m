function [q,solver,native]=Solve(c,z,u,h,U,W,o)
cp.Budget('check');
runtime=cp.AmplRuntime();folder=cp.RuntimeDirectory();root=fileparts(fileparts(mfilename('fullpath')));
copyfile(fullfile(root,'model.mod'),fullfile(folder,'model.mod'));N=o.intervals;v=c.vehicle;
f=fopen(fullfile(folder,'data.dat'),'w');closer=onCleanup(@()fclose(f));
names={'N','U','W','lw','vmax','amax','phimax','wmax','margin','band','turn','min_time','max_time','time_weight','acceleration_weight','steer_weight'};
values=[N,size(U,1),size(W,1),v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.margin,o.band,o.turn,o.minimumTime,o.maximumTime,o.timeWeight,o.accelerationWeight,o.steerWeight];
for j=1:numel(names),fprintf(f,'param %s:=%.17g;\n',names{j},values(j));end
mat(f,'t1 k1 tx1 ty1 nx1 ny1 lo1 hi1 b1',U,1);
mat(f,'t2 k2 l2 tx2 ty2 nx2 ny2 b2 ox2 oy2 so2',W,1);
mat(f,'x0 y0 th0',z(:,1:3),0);
mat(f,'bx body_y',[v.lw+v.lf,-v.lr,-v.lr,v.lw+v.lf;v.lb/2*[1 1 -1 -1]]',1);
t=c.task;mat(f,'boundary',[t.x0 t.y0 t.theta0 t.xf t.yf z(end,3)]',1);clear closer;
f=fopen(fullfile(folder,'initial.run'),'w');closer=onCleanup(@()fclose(f));fprintf(f,'let tf:=%.17g;\n',N*h);
names={'x','y','theta','v','phi'};
for j=1:5,fprintf(f,['let ',names{j},'[%d]:=%.17g;\n'],[(0:N)' z(:,j)]');end
names={'a','omega'};
for j=1:2,fprintf(f,['let ',names{j},'[%d]:=%.17g;\n'],[(0:N-1)' u(:,j)]');end
clear closer;
f=fopen(fullfile(folder,'solve.run'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'reset;model model.mod;data data.dat;include initial.run;\noption solver "%s";\n',strrep(runtime.ipopt,'\','/'));
fprintf(f,'option ipopt_options "tol=%.9g acceptable_tol=%.9g max_iter=%d max_cpu_time=%.9g print_level=5 linear_solver=ma57 mu_strategy=adaptive bound_relax_factor=0";\n',o.solverTolerance,1e-4,o.maxIterations,o.maxCpuSeconds);
fprintf(f,'solve;\nprintf "%%d\\n%%s\\n%%s\\n",solve_result_num,solve_result,solve_message > "status.txt";\n');
fprintf(f,'printf "%%.17g %%.17g\\n",h,cost > "cost.txt";\n');
fprintf(f,'printf {i in 0..N} "%%.17g %%.17g %%.17g %%.17g %%.17g\\n",x[i],y[i],theta[i],v[i],phi[i] > "states.txt";\n');
fprintf(f,'printf {i in 0..N-1} "%%.17g %%.17g\\n",a[i],omega[i] > "controls.txt";\n');clear closer;
[process,log]=cp.RunAmpl(runtime,folder,'solve.run',95);f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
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
function mat(f,names,A,offset)
if isempty(A),return;end
fprintf(f,'param: %s :=\n',names);
fprintf(f,['%d' repmat(' %.17g',1,size(A,2)) '\n'],[(offset:offset+size(A,1)-1)' A]');fprintf(f,';\n');
end