function [q,solver,native]=Solve(c,z,u,h,planes,o)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=o.intervals;v=c.vehicle;polygons=parking.PolygonData(c);M=polygons.count;
counts=cellfun(@(p)size(p,1),polygons.vertices);last=cumsum(counts);first=last-counts+1;P=vertcat(polygons.vertices{:});
names={'N','M','E','lw','vmax','amax','phimax','wmax','support_tol','min_time','max_time','time_weight','acceleration_weight','rate_weight'};
values=[N,M,size(P,1),v.lw,v.vmax,v.amax,v.phimax,v.wmax,o.supportTolerance,o.minimumTime,o.maximumTime,o.timeWeight,o.accelerationWeight,o.steeringRateWeight];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d.first=cp.NlpArray(first);d.last=cp.NlpArray(last);
d=cp.NlpColumns(d,'ox oy',P);
d.bx=cp.NlpArray([v.lw+v.lf,v.lw+v.lf,-v.lr,-v.lr]);
d.body_y=cp.NlpArray(v.lb/2*[1 -1 -1 1]);
t=c.task;d.boundary=cp.NlpArray([t.x0 t.y0 t.theta0 t.xf t.yf z(end,3)]);
start=cp.NlpColumns(struct(),'x y theta v phi',z,0);
start=cp.NlpColumns(start,'a omega',u,0);
out=struct('cost','h cost','states','x y theta v phi','controls','a omega');
start.tf=N*h;
K=size(planes,1);
start.angle=cp.NlpArray(atan2(planes(:,:,2),planes(:,:,1)),[0 1]);
start.mu=cp.NlpArray(planes(:,:,3),[0 1]);
out.planes='nx ny mu';
opt=struct('tol',o.solverTolerance,'acceptable_tol',o.solverTolerance,...
    'max_iter',o.maxIterations,'max_cpu_time',o.maxCpuSeconds,'print_level',3,'mu_strategy','adaptive');
opt.bound_relax_factor=1e-10;opt.constr_viol_tol=1e-8;
[process,log]=cp.RunNlp('HullLocal','model',folder,d,start,opt,out,2*o.maxCpuSeconds+30);
f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);q=[];native=struct();
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
end
if ~all(cellfun(@(name)isfile(fullfile(folder,name)),{'states.txt','controls.txt','cost.txt'})),solver.success=false;return;end
z=readmatrix(fullfile(folder,'states.txt'),'FileType','text');u=readmatrix(fullfile(folder,'controls.txt'),'FileType','text');cost=readmatrix(fullfile(folder,'cost.txt'),'FileType','text');
if M>0
 p=readmatrix(fullfile(folder,'planes.txt'),'FileType','text');
 if ~isequal(size(p),[K*M 3])||~isreal(p)||any(~isfinite(p),'all'),solver.success=false;solver.message='Invalid separating hyperplanes.';return;end
 planes=permute(reshape(p,M,K,3),[2 1 3]);
else,planes=zeros(K,0,3);end
if ~isequal(size(z),[N+1 5])||~isequal(size(u),[N 2])||numel(cost)~=2|| ...
 ~isreal(z)||~isreal(u)||~isreal(cost)||any(~isfinite([z(:);u(:);cost(:)]))||cost(1)<=0
 solver.success=false;solver.message='Invalid native state/control/time output.';return;
end
h=cost(1);check=hsupport.Check(c,z,u,h,planes,o);solver.objective=cost(2);solver.check=check;solver.success=solver.success&&check.success;
q=struct('t',(0:N)'*h,'x',z(:,1),'y',z(:,2),'theta',unwrap(z(:,3)),'v',z(:,4),'phi',z(:,5),'a',[u(:,1);u(end,1)],'omega',[u(:,2);u(end,2)]);
native=struct('states',z,'controls',u,'h',h,'planes',planes,'check',check);
end
