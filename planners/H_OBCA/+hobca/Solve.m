function [trajectory,solver] = Solve(c,initial,polygons,lambda,mu,options)
% MATLAB/CasADi port of the paper equations; dual initialization is solved first.
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=numel(initial.t);M=polygons.count;counts=cellfun(@(a)size(a,1),polygons.A);E=sum(counts);last=cumsum(counts);first=last-counts+1;
A=vertcat(polygons.A{:});b=vertcat(polygons.b{:});v=c.vehicle;g=[v.lw+v.lf v.lr v.lb/2 v.lb/2];
d=struct('N',N,'M',M,'E',E);
d.first=cp.NlpArray(first);d.last=cp.NlpArray(last);
d.A=cp.NlpArray(A,[1 1]);d.b=cp.NlpArray(b);d.g=cp.NlpArray(g);
dualData=d;dualData.pose=cp.NlpArray([initial.x initial.y initial.theta],[1 1]);
dualStart=struct();dualStart.lambda=cp.NlpArray(lambda,[1 1]);dualStart.mu=cp.NlpArray(mu,[1 1 1]);
opt=struct('tol',1e-9,'acceptable_tol',1e-9,'max_iter',options.maxIterations,...
    'max_cpu_time',options.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
old=pwd;restore=onCleanup(@()cd(old));cd(folder);
stage=struct('status','dual_status','save','multipliers');
[process,log]=cp.RunNlp('H_OBCA','dual',folder,dualData,dualStart,opt,struct(),100,stage);
writeLog('dual.log',log);
aux=readStatus('dual_status.txt',process,log);solver=aux;solver.dual_initialization=aux;solver.working_directory=folder;trajectory=[];
if ~aux.success,solver.message=['Distance-dual initialization failed: ',aux.message];return;end
names={'lw','vmax','amax','phimax','wmax','dmin','tref','scale_min','scale_max','time_weight'};
values=[v.lw v.vmax v.amax v.phimax v.wmax options.clearance initial.t(end) options.timeScale options.timeWeightPerSecond];
for j=1:numel(names),d.(names{j})=values(j);end
t=c.task;d.boundary=cp.NlpArray([t.x0 t.y0 t.theta0 0 t.xf t.yf initial.theta(end) 0]);
d.q_control=cp.NlpArray(options.controlWeights);d.q_rate=cp.NlpArray(options.rateWeights);
u=struct('tf',initial.t(end));
initial.phi([1 end])=0;initial.omega=[diff(initial.phi)./diff(initial.t);0];
for key={'x','y','theta','v','phi'}
    name=key{1};u.(name)=cp.NlpArray(initial.(name));
end
for key={'omega','a'}
    name=key{1};z=initial.(name);u.(name)=cp.NlpArray(z(1:N-1));
end
out=struct('states','@t x y theta v phi','controls','omega a','lambda','lambda','mu','mu','cost','cost');
stage=struct('load','multipliers','save','restart');
for attempt=1:options.maxRestarts+1
    if attempt>1,stage.load='restart';end
    [process,log]=cp.RunNlp('H_OBCA','model',folder,d,u,opt,out,100,stage);
    writeLog(sprintf('solver_%d.log',attempt),log);
    current=readStatus('status.txt',process,log);solver=current;solver.dual_initialization=aux;solver.working_directory=folder;solver.attempts=attempt;
    if solver.success||process~=0||~isfile('restart.json'),break;end
end
if isfile('states.txt')&&isfile('controls.txt')
    z=readmatrix('states.txt','FileType','text');u=readmatrix('controls.txt','FileType','text');
    if isequal(size(z),[N 6])&&isequal(size(u),[N-1 2])&&isreal(z)&&isreal(u)&&all(isfinite(z),'all')&&all(isfinite(u),'all')&&all(diff(z(:,1))>0)
        phi=z(:,6);a=[u(:,2);0];omega=[u(:,1);0];
        trajectory=struct('t',z(:,1),'x',z(:,2),'y',z(:,3),'theta',z(:,4),'v',z(:,5),'phi',phi,'a',a,'omega',omega);
        if all(cellfun(@isfile,{'lambda.txt','mu.txt','cost.txt'}))
            l=readmatrix('lambda.txt','FileType','text');m=readmatrix('mu.txt','FileType','text');cost=readmatrix('cost.txt','FileType','text');
            if numel(l)==N*E&&numel(m)==N*M*4&&isscalar(cost)&&isreal(l)&&isreal(m)&&isreal(cost)&&all(isfinite([l(:);m(:);cost]))
                lambda=reshape(l,E,N)';mu=permute(reshape(m,4,M,N),[3 2 1]);
                solver.check=hobca.Check(c,trajectory,lambda,mu,polygons,initial.t(end),options);
                solver.objective=cost;solver.objective_error=abs(cost-solver.check.objective);
                solver.success=solver.success&&solver.check.success&&solver.objective_error<1e-6;
            else,solver.success=false;solver.message='Invalid native dual/cost output.';end
        else,solver.success=false;solver.message='Native dual/cost output missing.';end

    else,solver.success=false;solver.message='Invalid solver output.';end
else,solver.success=false;solver.message='Solver output missing.';end
end
function r=readStatus(file,process,log)
r=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log);
if isfile(file)
    lines=splitlines(string(fileread(file)));r.solve_result_num=str2double(lines(1));r.message=char(join(lines(2:end),newline));
    r.success=process==0&&r.solve_result_num>=0&&r.solve_result_num<100&&strcmp(lines(2),'solved');
end
end
function writeLog(name,log)
f=fopen(name,'w');fprintf(f,'%s',log);fclose(f);
end
