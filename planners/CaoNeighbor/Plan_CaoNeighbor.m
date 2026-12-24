function result=Plan_CaoNeighbor(c)
% Cao, Li and Deng (2025), Sec. V only. The common HA* seed takes the
% place of the paper's separate multi-resolution trajectory generator.
cp.Budget('check');
result=cp.EmptyResult('CaoNeighbor',c.id,'trajectory');
o=struct('nodes',400,'scale',1.8,'wz',1,'wu',.35,'wN',1, ...
    'sample',.15,'neighbors',78,'dmin',.001,'maxRounds',6);
base=hobca.Config();raw=cp.InitialSearch(c,base.search);
result.diagnostics=struct('options',o,'search',raw);
if ~raw.success
 result.status.code='search_failed';result.status.message='Common initialization failed.';return
end
q=cp.OptimizationSeed(c,raw,o.nodes);q.t=q.t*o.scale;q.v=q.v/o.scale;q.a=q.a/o.scale^2;
ref=q;pol=parking.PolygonData(c);N=o.nodes;M=pol.count;
cloud={};tag={};
for j=1:M
 u=pol.vertices{j};e=u([2:end 1],:)-u;
 for r=1:size(e,1)
  n=max(1,ceil(norm(e(r,:))/o.sample));
  cloud{end+1,1}=u(r,:)+(0:n-1)'/n*e(r,:);tag{end+1,1}=j*ones(n,1);
 end
end
cloud=vertcat(cloud{:});tag=vertcat(tag{:});
tree=KDTreeSearcher(cloud);k=min(o.neighbors,size(cloud,1));
previous=false(N,M);old=cell(N,M);
for pass=1:o.maxRounds
 cp.Budget('check');
 nn=knnsearch(tree,[q.x,q.y],'K',k);near=tag(nn);
 active=false(N,M);
 for j=1:M,active(:,j)=any(near==j,2);end
 if isequal(previous,active)
  result.status.code='unchanged_neighbor_set';result.status.message='Contact persisted without a change of nearest obstacles.';return
 end
 [q,solver,old]=solveSparse(c,q,ref,pol,active,old,o);
 result.solver=solver;
 result.diagnostics.round(pass).active=active;
 result.diagnostics.round(pass).flag=solver.solve_result_num;
 result.diagnostics.round(pass).reused=nnz(previous&active);
 if ~solver.success
  result.status.code='optimization_failed';result.status.message=solver.message;return
 end
 [safe,gap]=parking.FootprintClearance([q.x,q.y,q.theta],c,0);
 result.diagnostics.round(pass).minimum_clearance=min(gap);
 result.diagnostics.round(pass).hits=nnz(gap<=0);
 if safe
  result.trajectory=q;
  result.status=struct('success',true,'code','solved','message','Neighbor-constrained solve passed all polygon checks.');return
 end
 previous=active;
end
result.status.code='full_check_collision';result.status.message='Neighbor updates exhausted.';
end

function [traj,sol,next]=solveSparse(c,q,ref,pol,active,old,o)
root=fileparts(mfilename('fullpath'));runtime=cp.AmplRuntime();
work=getenv('COMMONPARKING_WORK');if isempty(work),work=fullfile(root,'scratch');end
if ~isfolder(work),mkdir(work);end
folder=tempname(work);mkdir(folder);copyfile(fullfile(root,'CaoNeighbor.mod'),fullfile(folder,'model.mod'));
N=o.nodes;[idx,jdx]=find(active);P=numel(idx);v=c.vehicle;next=cell(size(old));traj=[];
ne=cellfun(@(x)size(x,1),pol.A);last=cumsum(ne(jdx));first=last-ne(jdx)+1;F=last(end);
A=vertcat(pol.A{jdx});b=vertcat(pol.b{jdx});g=[v.lw+v.lf;v.lr;v.lb/2;v.lb/2];
% Eq. (11) as printed is a nonnegative function with a zero feasible
% minimum. New pairs take that exact starting point, never a feasibility
% certificate. Retain the last dual multipliers only for overlapping pairs.
lambda=zeros(F,1);mu=zeros(P,4);
for p=1:P
 prev=old{idx(p),jdx(p)};if isempty(prev),continue;end
 lambda(first(p):last(p))=prev.l;mu(p,:)=prev.m;
end
f=fopen(fullfile(folder,'data.dat'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'param N:=%d;\nparam P:=%d;\nparam F:=%d;\n',N,P,F);
fprintf(f,'param: idx first last :=\n');fprintf(f,'%d %d %d %d\n',[(1:P)' idx first last]');fprintf(f,';\n');
fprintf(f,'param A: 1 2 :=\n');fprintf(f,'%d %.17g %.17g\n',[(1:F)' A]');fprintf(f,';\n');
writeVector(f,'b',b);writeVector(f,'g',g);
t=c.task;writeVector(f,'boundary',[t.x0 t.y0 t.theta0 0 t.xf t.yf ref.theta(end) 0]);
names={'lw','vmax','amax','phimax','wmax','dmin','tref','wz','wu','wN'};
values=[v.lw v.vmax v.amax v.phimax v.wmax o.dmin ref.t(end) o.wz o.wu o.wN];
for i=1:numel(names),fprintf(f,'param %s:=%.17g;\n',names{i},values(i));end
fprintf(f,'param z: 1 2 3 4 5 :=\n');
fprintf(f,'%d %.17g %.17g %.17g %.17g %.17g\n',[(1:N)' ref.x ref.y ref.theta ref.v ref.phi]');fprintf(f,';\n');clear closer
f=fopen(fullfile(folder,'solve.run'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'reset;model model.mod;data data.dat;\noption solver "%s";\n',strrep(runtime.ipopt,'\','/'));
fprintf(f,'option ipopt_options "tol=1e-7 acceptable_tol=1e-5 constr_viol_tol=1e-8 acceptable_constr_viol_tol=1e-7 bound_relax_factor=0 max_iter=500 max_cpu_time=80 print_level=3 mu_strategy=adaptive linear_solver=ma57";\n');
for key={'x','y','theta','v','phi','a','omega'}
 k=key{1};count=N-ismember(k,{'a','omega'});vec=q.(k);
 fprintf(f,['let ',k,'[%d]:=%.17g;\n'],[(1:count)' vec(1:count)]');
end
fprintf(f,'let lambda[%d]:=%.17g;\n',[(1:F)' lambda]');
for k=1:4,fprintf(f,['let mu[%d,',num2str(k),']:=%.17g;\n'],[(1:P)' mu(:,k)]');end
fprintf(f,'solve;\nprintf "%%d\\n%%s\\n%%s\\n",solve_result_num,solve_result,solve_message > "status.txt";\n');
fprintf(f,'printf {i in 1..N} "%%.17g %%.17g %%.17g %%.17g %%.17g\\n",x[i],y[i],theta[i],v[i],phi[i] > "states.txt";\n');
fprintf(f,'printf {i in 1..N-1} "%%.17g %%.17g\\n",a[i],omega[i] > "controls.txt";\n');
fprintf(f,'printf {r in 1..F} "%%.17g\\n",lambda[r] > "lambda.txt";\n');
fprintf(f,'printf {p in 1..P} "%%.17g %%.17g %%.17g %%.17g\\n",mu[p,1],mu[p,2],mu[p,3],mu[p,4] > "mu.txt";\n');clear closer
[process,log]=cp.RunAmpl(runtime,folder,'solve.run',100);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
sol=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);
file=fullfile(folder,'status.txt');if ~isfile(file),return;end
lines=splitlines(string(fileread(file)));flag=str2double(lines(1));message=char(join(lines(2:end),newline));
sol.solve_result_num=flag;sol.message=message;
sol.native_converged=process==0&&flag>=0&&flag<200&&(contains(lower(message),'optimal')||contains(lower(message),'acceptable'));
if ~sol.native_converged,return;end
z=readmatrix(fullfile(folder,'states.txt'),'FileType','text');u=readmatrix(fullfile(folder,'controls.txt'),'FileType','text');
l=readmatrix(fullfile(folder,'lambda.txt'),'FileType','text');m=readmatrix(fullfile(folder,'mu.txt'),'FileType','text');
assert(isequal(size(z),[N 5])&&isequal(size(u),[N-1 2])&&all(isfinite([z(:);u(:);l(:);m(:)])));
for p=1:P,next{idx(p),jdx(p)}=struct('l',l(first(p):last(p)),'m',m(p,:));end
h=ref.t(end)/(N-1);rhs=[z(1:end-1,4).*cos(z(1:end-1,3)),z(1:end-1,4).*sin(z(1:end-1,3)),z(1:end-1,4).*tan(z(1:end-1,5))/v.lw,u];
sol.maximum_dynamics_residual=max(abs(diff(z)-h*rhs),[],'all');
sol.success=sol.maximum_dynamics_residual<=1e-6;
traj=struct('t',ref.t,'x',z(:,1),'y',z(:,2),'theta',z(:,3),'v',z(:,4),'phi',z(:,5),'a',[u(:,1);0],'omega',[u(:,2);0]);
end
function writeVector(f,name,x)
fprintf(f,'param %s:=\n',name);fprintf(f,'%d %.17g\n',[(1:numel(x))' x(:)]');fprintf(f,';\n');
end
