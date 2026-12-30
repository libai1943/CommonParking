function [q,solver,details]=Solve(c,initial,polygons,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=o.intervals;M=polygons.count;
poses=[initial.x,initial.y,unwrap(initial.theta)];mid=(poses(1:end-1,:)+poses(2:end,:))/2;
[lambda,~]=se2mpc.DualSeed(c,mid,polygons);mu=zeros(N,M,2,4);offset=0;
for j=1:M
 A=polygons.A{j};indices=offset+(1:size(A,1));offset=indices(end);normal=lambda(:,indices)*A;
 for side=1:2
  theta=poses(side:side+N-1,3);local=-[cos(theta).*normal(:,1)+sin(theta).*normal(:,2),-sin(theta).*normal(:,1)+cos(theta).*normal(:,2)];
  mu(:,j,side,:)=reshape([max(local(:,1),0),max(-local(:,1),0),max(local(:,2),0),max(-local(:,2),0)],N,1,1,4);
 end
end
counts=cellfun(@(p)size(p,1),polygons.vertices);E=sum(counts);last=cumsum(counts);first=last-counts+1;
v=c.vehicle;A=vertcat(polygons.A{:});b=vertcat(polygons.b{:});g=[v.lw+v.lf,v.lr,v.lb/2,v.lb/2];
names={'N','M','E','lw','vmax','amax','phimax','wmax','dmin','min_dt','speed_cost'};
values=[N,M,E,v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.clearance,o.minimumDt,o.speedCost];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d.first=cp.NlpArray(first);d.last=cp.NlpArray(last);
d.A=cp.NlpArray(A,[1 1]);d.b=cp.NlpArray(b);
d.g=cp.NlpArray(g);
d.radius=hypot(max(v.lw+v.lf,v.lr),v.lb/2);
task=c.task;d.boundary=cp.NlpArray([task.x0 task.y0 task.theta0 task.xf task.yf task.thetaf]);
start=struct('h',initial.t(end)/N);
for key={'x','y','theta','v','phi'}
    name=key{1};start.(name)=cp.NlpArray(initial.(name),0);
end
start.lambda=cp.NlpArray(lambda,[0 1]);start.mu=cp.NlpArray(mu,[0 1 1 1]);
out=struct('cost','h cost','poses','x y theta','controls','v phi','lambda','lambda','mu','mu');
opt=struct('tol',o.solverTolerance,'acceptable_tol',o.solverTolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
[process,log]=cp.RunNlp('SE2_NMPC','model',folder,d,start,opt,out,2*o.maxCpuSeconds+30);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);q=[];details=struct();
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
if ~all(cellfun(@(name)isfile(fullfile(folder,name)),{'poses.txt','controls.txt','cost.txt'})),solver.success=false;return;end
p=readmatrix(fullfile(folder,'poses.txt'),'FileType','text');u=readmatrix(fullfile(folder,'controls.txt'),'FileType','text');cost=readmatrix(fullfile(folder,'cost.txt'),'FileType','text');
if ~isequal(size(p),[N+1 3])||~isequal(size(u),[N+1 2])||numel(cost)~=2|| ...
 ~isreal(p)||~isreal(u)||~isreal(cost)||any(~isfinite([p(:);u(:);cost(:)]))||cost(1)<=0
 solver.success=false;solver.message='Invalid native state/control/time output.';return;
end
if M>0
 l=readmatrix(fullfile(folder,'lambda.txt'),'FileType','text');m=readmatrix(fullfile(folder,'mu.txt'),'FileType','text');
 if numel(l)~=N*E||numel(m)~=N*M*8||any(~isfinite([l(:);m(:)]))||~isreal(l)||~isreal(m),solver.success=false;return;end
 lambda=reshape(l,E,N)';mu=permute(reshape(m,4,2,M,N),[4 3 2 1]);
else,lambda=zeros(N,0);mu=zeros(N,0,2,4);end
h=cost(1);check=se2mpc.Check(c,p,u,h,lambda,mu,polygons,o);solver.objective=cost(2);solver.check=check;solver.objective_error=abs(check.objective-cost(2));solver.success=solver.success&&check.success&&solver.objective_error<=1e-6*max(1,abs(cost(2)));
velocity=u(:,1);phi=u(:,2);q=struct('t',(0:N)'*h,'x',p(:,1),'y',p(:,2),'theta',unwrap(p(:,3)), ...
 'v',velocity,'phi',phi,'a',[diff(velocity)/h;0],'omega',[diff(phi)/h;0]);
details=struct('poses',p,'controls',u,'h',h,'lambda',lambda,'mu',mu,'check',check);
end
