function result=Plan_SuGlobal(c)
% Su et al., Control Engineering Practice, DOI 10.1016/j.conengprac.2025.106423.
% Global planning layer only, Section 2. Risk-field tracking is a separate controller.
% Geometry and solver I/O use the public CommonParking TriangleArea adapter.
cp.Budget('check');
result=cp.EmptyResult('SuGlobal',c.id,'trajectory');
o=triangle.Config();o.nodes=400;o.areaMargin=.01;
o.wj=.5;o.ww=3;o.maxIterations=800;o.maxCpuSeconds=85;
raw=cp.InitialSearch(c,o.search);
result.diagnostics=struct('options',o,'search',raw);
if ~raw.success
 result.status.code='search_failed';result.status.message='Shared initialization failed.';return
end
N=o.nodes;[initial,report]=SuSeed(c,raw,N);result.diagnostics.qp=report;
folder=cp.RuntimeDirectory();
vehicle=c.vehicle;

v=c.vehicle;N=o.nodes;polygons=parking.PolygonData(c);M=polygons.count;
p=polygons.vertices;counts=cellfun(@(q)size(q,1),p);last=cumsum(counts);first=last-counts+1;vertices=vertcat(p{:});V=size(vertices,1);following=(2:V+1)';following(last)=first;
areas=cellfun(@(q)polyarea(q(:,1),q(:,2)),p);task=c.task;goalTheta=task.thetaf+2*pi*round((initial.theta(end)-task.thetaf)/(2*pi));
margin=0;if isfield(o,'collisionMargin'),margin=o.collisionMargin;end;
envelopeLf=v.lf+margin;envelopeLr=v.lr+margin;envelopeWidth=v.lb+2*margin;
parameters=[v.lw;envelopeLf;envelopeLr;envelopeWidth;v.v_forward;-v.v_reverse;v.a_accel;-v.a_brake;v.phimax;v.wmax;N;V;task.x0;task.y0;task.theta0;task.xf;task.yf;goalTheta;0];
d=struct('M',M,'area_epsilon',o.areaMargin);
d.BasicParameters=cp.NlpArray(parameters);
d.first=cp.NlpArray(first);d.last=cp.NlpArray(last);
d.following=cp.NlpArray(following);d.area=cp.NlpArray(areas);
d.Obstacle=cp.NlpArray(vertices,[1 1]);
d=triangle.AttachAreaBranches(d,initial,p,vertices,v);
d.wj=o.wj;d.ww=o.ww;
u=struct('tf',initial.t(end));
for key={'x','y','theta','v','phi'}
    name=key{1};u.(name)=cp.NlpArray(initial.(name));
end
h=initial.t(end)/(N-1);a=initial.a;w=initial.omega;
u.a=cp.NlpArray(a);u.w=cp.NlpArray(w);
model='SuGlobal';
opt=struct('max_cpu_time',o.maxCpuSeconds,'max_iter',o.maxIterations,'tol',1e-7,...
    'constr_viol_tol',1e-8,'acceptable_constr_viol_tol',1e-8,'bound_relax_factor',0,...
    'bound_push',1e-4,'mu_strategy','adaptive','print_level',3);
out=struct('time','tf','states','x y theta v phi a w');
opt.acceptable_tol=1e-5;opt.acceptable_iter=3;opt.acceptable_constr_viol_tol=1e-7;
[process,log]=cp.RunNlp('SuGlobal',model,folder,d,u,opt,out,100,struct('status','status1'));
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'native_converged',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);
solver.stage_flags=nan(1,1);good=false(1,1);solver.stage_messages=cell(1,1);
for i=1:1
 file=fullfile(folder,sprintf('status%d.txt',i));if ~isfile(file),continue;end
 lines=splitlines(string(fileread(file)));flag=str2double(lines(1));message=char(join(lines(2:end),newline));
 solver.stage_flags(i)=flag;solver.stage_messages{i}=message;solver.solve_result_num=flag;
 good(i)=flag>=0&&flag<200&&(contains(lower(message),'optimal')||contains(lower(message),'acceptable'));
end
solver.native_converged=process==0&&all(good);
result.solver=solver;
result.status.code='optimization_failed';result.status.message=log;
if ~solver.native_converged,return;end

q=readmatrix(fullfile(folder,'states.txt'),'FileType','text');tf=readmatrix(fullfile(folder,'time.txt'),'FileType','text');
assert(isequal(size(q),[N 7])&&all(isfinite(q),'all')&&isreal(q)&&isscalar(tf)&&isfinite(tf)&&tf>0);
h=tf/(N-1);
rhs=[q(1:end-1,4).*cos(q(1:end-1,3)),q(1:end-1,4).*sin(q(1:end-1,3)),q(1:end-1,4).*tan(q(1:end-1,5))/vehicle.lw,q(1:end-1,6:7)];
solver.maximum_dynamics_residual=max(abs(diff(q(:,1:5))-h*rhs),[],'all');
solver.max_abs_jerk=max(abs(diff(q(:,6))/h));
solver.max_curvature_rate=max(abs(q(:,7)./(vehicle.lw*cos(q(:,5)).^2)));
[safe,gap]=parking.FootprintClearance(q(:,1:3),c,0);solver.node_collision_count=nnz(gap<=0);solver.minimum_node_separation=min(gap);
solver.success=solver.native_converged&&solver.maximum_dynamics_residual<1e-6&&safe;
result.solver=solver;

result.trajectory=struct('t',linspace(0,tf,N)','x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,4),'phi',q(:,5),'a',q(:,6),'omega',q(:,7));
if solver.success
 result.status=struct('success',true,'code','solved','message','Global trajectory optimization converged after path and speed QPs.');
else
 result.status.code='invalid_solution';result.status.message='Dynamics or polygon test failed.';
end
end
