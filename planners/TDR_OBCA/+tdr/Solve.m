function [q,solver,native] = Solve(c,initial,lambda,mu,d,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
p=parking.PolygonData(c);N=numel(initial.t);M=p.count;counts=cellfun(@(z)size(z,1),p.A);
E=sum(counts);last=cumsum(counts);first=last-counts+1;A=vertcat(p.A{:});b=vertcat(p.b{:});v=c.vehicle;
names={'N','M','E','lw','vmax','amax','phimax','wmax','epsilon','h'};
values=[N,M,E,v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.strictDistance,initial.t(end)/(N-1)];
distanceSeed=d;
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d.first=cp.NlpArray(first);d.last=cp.NlpArray(last);
d.A=cp.NlpArray(A,[1 1]);d.b=cp.NlpArray(b);
d.g=cp.NlpArray([v.lw+v.lf,v.lr,v.lb/2,v.lb/2]);d.weights=cp.NlpArray(o.weights);
d.boundary=cp.NlpArray([c.task.x0,c.task.y0,c.task.theta0,0,c.task.xf,c.task.yf,initial.theta(end),0]);
initial.phi(1)=0;initial.omega=[diff(initial.phi)./diff(initial.t);0];
start=struct();
for key={'x','y','theta','v','phi','a','omega'}
    name=key{1};n=N-ismember(name,{'omega','a'});z=initial.(name);
    start.(name)=cp.NlpArray(z(1:n));
end
start.lambda=cp.NlpArray(lambda(2:N,:),[2 1]);
start.d=cp.NlpArray(distanceSeed(2:N,:),[2 1]);
start.mu=cp.NlpArray(mu(2:N,:,:),[2 1 1]);
out=struct('objective','cost','states','x y theta v phi','controls','omega a',...
    'lambda','lambda','mu','mu','d','d');
opt=struct('tol',o.tolerance,'acceptable_tol',o.tolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
[process,log]=cp.RunNlp('TDR_OBCA','model',folder,d,start,opt,out,2*o.maxCpuSeconds+30);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);q=[];native=struct();
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
files={'states','controls','lambda','mu','d','objective'};data=cell(size(files));
for j=1:numel(files)
 file=fullfile(folder,[files{j},'.txt']);if ~isfile(file),solver.success=false;return;end
 data{j}=readmatrix(file,'FileType','text');if ~isreal(data{j})||any(~isfinite(data{j}),'all'),solver.success=false;solver.message='Invalid native output.';return;end
end
X=data{1};U=data{2};assert(isequal(size(X),[N,5])&&isequal(size(U),[N-1,2]));
lambda=reshape(data{3},E,N-1)';mu=permute(reshape(data{4},4,M,N-1),[3,2,1]);d=reshape(data{5},M,N-1)';
phi=X(:,5);q=struct('t',initial.t,'x',X(:,1),'y',X(:,2),'theta',X(:,3),'v',X(:,4), ...
 'phi',phi,'a',[U(:,2);0],'omega',[U(:,1);0]);
check=tdr.Check(c,q,lambda,mu,d,o,initial.theta(end));solver.check=check;solver.objective=data{6};
solver.success=solver.success&&check.success&&abs(check.objective-data{6})<1e-5*max(1,abs(data{6}));
native=struct('lambda',lambda,'mu',mu,'d',d,'check',check,'goal_heading',initial.theta(end));
end
