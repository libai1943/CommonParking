function result=Plan_FuzzyGoal(c)
% Zhang et al., IEEE T-IV, DOI 10.1109/TIV.2023.3311536.
% 3 single-objective NLPs produce the payoff matrix, followed by additive FGP.
% Geometry and solver I/O use the public CommonParking TriangleArea adapter.
cp.Budget('check');
result=cp.EmptyResult('FuzzyGoal',c.id,'trajectory');
o=triangle.Config();o.nodes=400;o.areaMargin=.01;
o.tcap=40;o.maxIterations=500;o.maxCpuSeconds=28;
raw=cp.InitialSearch(c,o.search);
result.diagnostics=struct('options',o,'search',raw);
if ~raw.success
 result.status.code='search_failed';result.status.message='Shared initialization failed.';return
end
N=o.nodes;initial=cp.OptimizationSeed(c,raw,N);
runtime=cp.AmplRuntime();root=fileparts(mfilename('fullpath'));
work=getenv('COMMONPARKING_WORK');if isempty(work),work=fullfile(root,'scratch');end
if ~isfolder(work),mkdir(work);end
folder=tempname(work);mkdir(folder);
copyfile(fullfile(root,'FuzzyGoal.mod'),fullfile(folder,'model.mod'));
vehicle=c.vehicle;
assert(vehicle.wmax/(vehicle.lw*cos(vehicle.phimax)^2)<0.6,'Reinstate explicit curvature-rate constraint for a different vehicle.');
v=c.vehicle;N=o.nodes;polygons=parking.PolygonData(c);M=polygons.count;
p=polygons.vertices;counts=cellfun(@(q)size(q,1),p);last=cumsum(counts);first=last-counts+1;vertices=vertcat(p{:});V=size(vertices,1);following=(2:V+1)';following(last)=first;
areas=cellfun(@(q)polyarea(q(:,1),q(:,2)),p);task=c.task;goalTheta=task.thetaf+2*pi*round((initial.theta(end)-task.thetaf)/(2*pi));
margin=0;if isfield(o,'collisionMargin'),margin=o.collisionMargin;end;
envelopeLf=v.lf+margin;envelopeLr=v.lr+margin;envelopeWidth=v.lb+2*margin;
parameters=[v.lw;envelopeLf;envelopeLr;envelopeWidth;v.v_forward;-v.v_reverse;v.a_accel;-v.a_brake;v.phimax;v.wmax;N;V;task.x0;task.y0;task.theta0;task.xf;task.yf;goalTheta;0];
f=fopen(fullfile(folder,'data.dat'),'w');closer=onCleanup(@()fclose(f));
writeVector(f,'BasicParameters',parameters);fprintf(f,'param M:=%d;\nparam area_epsilon:=%.17g;\n',M,o.areaMargin);
writeVector(f,'first',first);writeVector(f,'last',last);writeVector(f,'following',following);writeVector(f,'area',areas);
triangle.AttachAreaBranches(f,initial,p,vertices,v);
fprintf(f,'param Obstacle: 1 2 :=\n');fprintf(f,'%d %.17g %.17g\n',[(1:V)' vertices]');fprintf(f,';\n');clear closer;
f=fopen(fullfile(folder,'initial.run'),'w');closer=onCleanup(@()fclose(f));fprintf(f,'let tf:=%.17g;\n',initial.t(end));
fields={'x','y','theta','v','phi'};
for k=1:5,fprintf(f,['let ',fields{k},'[%d]:=%.17g;\n'],[(1:N)' initial.(fields{k})]');end
h=initial.t(end)/(N-1);a=[diff(initial.v)/h;0];w=[diff(initial.phi)/h;0];
fprintf(f,'let a[%d]:=%.17g;\n',[(1:N)' a]');fprintf(f,'let w[%d]:=%.17g;\n',[(1:N)' w]');
clear closer
f=fopen(fullfile(folder,'ipopt.opt'),'w');
fprintf(f,'max_cpu_time %.9g\nmax_iter %d\ntol 1e-7\nacceptable_tol 1e-5\nacceptable_iter 3\nconstr_viol_tol 1e-8\nacceptable_constr_viol_tol 1e-7\nbound_relax_factor 0\nbound_push 0.0001\nmu_strategy adaptive\nlinear_solver ma57\nprint_level 3\n',o.maxCpuSeconds,o.maxIterations);fclose(f);
f=fopen(fullfile(folder,'solve.run'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'reset;model model.mod;data data.dat;\noption solver "%s";\nlet tcap:=%.17g;\n',strrep(runtime.ipopt,'\','/'),o.tcap);
goals={'speed_squared','curvature_rate_squared','duration','satisfaction'};
for pass=1:4
 if pass==1
  fprintf(f,'include initial.run;\n');
 elseif pass==4
  fprintf(f,'let {i in 1..3} aspiration[i]:=payoff[i,i];\n');
  fprintf(f,'let {i in 1..3} upper[i]:=aspiration[i]+1.05*max(1e-6, (max{j in 1..3} payoff[j,i])-aspiration[i]);\n');
  fprintf(f,'printf {i in 1..3} "%%.17g %%.17g %%.17g %%.17g %%.17g\\n",payoff[i,1],payoff[i,2],payoff[i,3],aspiration[i],upper[i] > "payoff.txt";\n');
 end
 fprintf(f,'objective %s;solve;\n',goals{pass});
 fprintf(f,'printf "%%d\\n%%s\\n%%s\\n",solve_result_num,solve_result,solve_message > "status%d.txt";\n',pass);
 fprintf(f,'if solve_result_num >= 200 then { exit 1; }\n');
 if pass<=3,fprintf(f,'let {j in 1..3} payoff[%d,j]:=J[j];\n',pass);end
end
fprintf(f,'printf {i in 1..3} "%%.17g %%.17g\\n",J[i],mu[i] > "final.txt";\n');
fprintf(f,'printf "%%.17g\\n",tf > "time.txt";\nprintf {i in 1..nfe} "%%.17g %%.17g %%.17g %%.17g %%.17g %%.17g %%.17g\\n",x[i],y[i],theta[i],v[i],phi[i],a[i],w[i] > "states.txt";\n');
clear closer;
[process,log]=cp.RunAmpl(runtime,folder,'solve.run',100);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'native_converged',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);
solver.stage_flags=nan(1,4);good=false(1,4);solver.stage_messages=cell(1,4);
for i=1:4
 file=fullfile(folder,sprintf('status%d.txt',i));if ~isfile(file),continue;end
 lines=splitlines(string(fileread(file)));flag=str2double(lines(1));message=char(join(lines(2:end),newline));
 solver.stage_flags(i)=flag;solver.stage_messages{i}=message;solver.solve_result_num=flag;
 good(i)=flag>=0&&flag<200&&(contains(lower(message),'optimal')||contains(lower(message),'acceptable'));
end
solver.native_converged=process==0&&all(good);
result.solver=solver;
result.status.code='optimization_failed';result.status.message=log;
if ~solver.native_converged,return;end
tab=readmatrix(fullfile(folder,'payoff.txt'),'FileType','text');final=readmatrix(fullfile(folder,'final.txt'),'FileType','text');
q=readmatrix(fullfile(folder,'states.txt'),'FileType','text');tf=readmatrix(fullfile(folder,'time.txt'),'FileType','text');
assert(isequal(size(q),[N 7])&&all(isfinite(q),'all')&&isreal(q)&&isscalar(tf)&&isfinite(tf)&&tf>0);
h=tf/(N-1);
rhs=[q(1:end-1,4).*cos(q(1:end-1,3)),q(1:end-1,4).*sin(q(1:end-1,3)),q(1:end-1,4).*tan(q(1:end-1,5))/vehicle.lw,q(1:end-1,6:7)];
solver.maximum_dynamics_residual=max(abs(diff(q(:,1:5))-h*rhs),[],'all');
solver.max_abs_jerk=max(abs(diff(q(:,6))/h));
solver.max_curvature_rate=max(abs(q(:,7)./(vehicle.lw*cos(q(:,5)).^2)));
[safe,gap]=parking.FootprintClearance(q(:,1:3),c,0);solver.node_collision_count=nnz(gap<=0);solver.minimum_node_separation=min(gap);
solver.success=solver.native_converged&&solver.maximum_dynamics_residual<1e-6&&solver.max_abs_jerk<=.50001&&safe;
result.solver=solver;
result.diagnostics.payoff=tab(:,1:3);result.diagnostics.ideal=tab(:,4);result.diagnostics.upper=tab(:,5);result.diagnostics.criteria=final(:,1);result.diagnostics.membership=final(:,2);
result.trajectory=struct('t',linspace(0,tf,N)','x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,4),'phi',q(:,5),'a',q(:,6),'omega',q(:,7));
if solver.success
 result.status=struct('success',true,'code','solved','message','All three individual objectives and additive FGP converged.');
else
 result.status.code='invalid_solution';result.status.message='Dynamics, jerk or polygon test failed.';
end
end
function writeVector(f,name,x)
fprintf(f,'param %s:=\n',name);fprintf(f,'%d %.17g\n',[(1:numel(x))' x(:)]');fprintf(f,';\n');
end


