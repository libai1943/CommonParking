function [trajectory,solver,native]=Solve(c,initial,o)
% Cubic collocation and an independent check of its local equations.
cp.Budget('check');
runtime=cp.AmplRuntime();folder=cp.RuntimeDirectory();root=fileparts(fileparts(mfilename('fullpath')));model='model.mod';if isfield(o,'eliminateCorners')&&o.eliminateCorners,model='model_eliminated.mod';end;copyfile(fullfile(root,model),fullfile(folder,'model.mod'));
v=c.vehicle;N=o.nodes;polygons=parking.PolygonData(c);M=polygons.count;
p=polygons.vertices;counts=cellfun(@(q)size(q,1),p);last=cumsum(counts);first=last-counts+1;vertices=vertcat(p{:});V=size(vertices,1);following=(2:V+1)';following(last)=first;
areas=cellfun(@(q)polyarea(q(:,1),q(:,2)),p);task=c.task;goalTheta=task.thetaf+2*pi*round((initial.theta(end)-task.thetaf)/(2*pi));
margin=0;if isfield(o,'collisionMargin'),margin=o.collisionMargin;end;
envelopeLf=v.lf+margin;envelopeLr=v.lr+margin;envelopeWidth=v.lb+2*margin;
parameters=[v.lw;envelopeLf;envelopeLr;envelopeWidth;v.v_forward;-v.v_reverse;v.a_accel;-v.a_brake;v.phimax;v.wmax;N;V;task.x0;task.y0;task.theta0;task.xf;task.yf;goalTheta;0];
f=fopen(fullfile(folder,'data.dat'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'param gamma:=%.17g;param krate:=%.17g;\n',o.jerk,o.kappaDot);writeVector(f,'BasicParameters',parameters);fprintf(f,'param M:=%d;\nparam area_epsilon:=%.17g;\n',M,o.areaMargin);
writeVector(f,'first',first);writeVector(f,'last',last);writeVector(f,'following',following);writeVector(f,'area',areas);
triangle.AttachAreaBranches(f,initial,p,vertices,v);
fprintf(f,'param Obstacle: 1 2 :=\n');fprintf(f,'%d %.17g %.17g\n',[(1:V)' vertices]');fprintf(f,';\n');clear closer;
f=fopen(fullfile(folder,'initial.run'),'w');closer=onCleanup(@()fclose(f));fprintf(f,'let tf:=%.17g;\n',initial.t(end));
fields={'x','y','theta','v','phi'};
for k=1:5,fprintf(f,['let ',fields{k},'[%d]:=%.17g;\n'],[(1:N)' initial.(fields{k})]');end
h=initial.t(end)/(N-1);a=[0;diff(initial.v)/h];a(end)=0;w=[0;diff(initial.phi)/h];
fprintf(f,'let a[%d]:=%.17g;\n',[(1:N)' a]');fprintf(f,'let w[%d]:=%.17g;\n',[(1:N)' w]');
body=[v.lw+envelopeLf envelopeWidth/2;v.lw+envelopeLf -envelopeWidth/2;-envelopeLr -envelopeWidth/2;-envelopeLr envelopeWidth/2];
for j=1:4
 if isfield(o,'eliminateCorners')&&o.eliminateCorners,continue;end
 label=char('A'+j-1);X=initial.x+body(j,1)*cos(initial.theta)-body(j,2)*sin(initial.theta);Y=initial.y+body(j,1)*sin(initial.theta)+body(j,2)*cos(initial.theta);
 fprintf(f,['let ',label,'X[%d]:=%.17g;\n'],[(1:N)' X]');fprintf(f,['let ',label,'Y[%d]:=%.17g;\n'],[(1:N)' Y]');
end
clear closer;
f=fopen(fullfile(folder,'ipopt.opt'),'w');fprintf(f,'max_cpu_time %.9g\nmax_iter %d\ntol 1e-7\nconstr_viol_tol 1e-8\nacceptable_constr_viol_tol 1e-8\nbound_relax_factor 0\nbound_push 0.0001\nmu_strategy adaptive\nlinear_solver ma57\nprint_level 3\n',o.maxCpuSeconds,o.maxIterations);fclose(f);
f=fopen(fullfile(folder,'solve.run'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'reset;model model.mod;data data.dat;include initial.run;\noption solver "%s";\nsolve;\n',strrep(runtime.ipopt,'\','/'));
fprintf(f,'printf "%%d\\n%%s\\n%%s\\n",solve_result_num,solve_result,solve_message > "status.txt";\n');
fprintf(f,'printf "%%.17g\\n",tf > "time.txt";\nprintf {i in 1..nfe} "%%.17g %%.17g %%.17g %%.17g %%.17g %%.17g %%.17g\\n",x[i],y[i],theta[i],v[i],phi[i],a[i],w[i] > "states.txt";\n');
fprintf(f,'printf {i in 1..nfe} "%%.17g %%.17g %%.17g %%.17g %%.17g %%.17g %%.17g %%.17g\\n",AX[i],AY[i],BX[i],BY[i],CX[i],CY[i],DX[i],DY[i] > "corners.txt";\n');clear closer;
[process,log]=cp.RunAmpl(runtime,folder,'solve.run',o.maxCpuSeconds+2);f=fopen(fullfile(folder,'solver.log'),'w');fprintf(f,'%s',log);fclose(f);
trajectory=[];native=struct();solver=struct('success',false,'native_converged',false,'process_exit_code',process,'solve_result_num',NaN,'message',log,'working_directory',folder);
if isfile(fullfile(folder,'status.txt'))
 lines=splitlines(string(fileread(fullfile(folder,'status.txt'))));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
 solver.native_converged=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&(contains(lower(solver.message),'optimal')||contains(lower(solver.message),'acceptable'));
end
if isfile(fullfile(folder,'states.txt'))&&isfile(fullfile(folder,'time.txt'))&&isfile(fullfile(folder,'corners.txt'))
 q=readmatrix(fullfile(folder,'states.txt'),'FileType','text');corners=readmatrix(fullfile(folder,'corners.txt'),'FileType','text');tf=readmatrix(fullfile(folder,'time.txt'),'FileType','text');
 if isequal(size(q),[N 7])&&isequal(size(corners),[N 8])&&isscalar(tf)&&isreal(q)&&isreal(corners)&&isreal(tf)&&all(isfinite(q),'all')&&all(isfinite(corners),'all')&&isfinite(tf)&&tf>0
  h=tf/(N-1);rhs=[q(2:end,4).*cos(q(2:end,3)),q(2:end,4).*sin(q(2:end,3)),q(2:end,4).*tan(q(2:end,5))/v.lw,q(2:end,6:7)];
  der=zeros(N-1,6);
  for k=1:3:N-1,der(k:k+2,:)=o.D*q(k:k+3,1:6);end
  solver.maximum_dynamics_residual=max(abs(der(:,1:5)-h*rhs),[],'all');
  solver.peak_jerk=max(abs(der(:,6)))/h;
  solver.peak_curvature_rate=max(abs(q(2:end,7)./(v.lw*cos(q(2:end,5)).^2)));
    exact=zeros(N,8);for j=1:4,exact(:,2*j-1)=q(:,1)+body(j,1)*cos(q(:,3))-body(j,2)*sin(q(:,3));exact(:,2*j)=q(:,2)+body(j,1)*sin(q(:,3))+body(j,2)*cos(q(:,3));end
  solver.maximum_corner_residual=max(abs(exact-corners),[],'all');
  [safe,gap]=parking.FootprintClearance(q(:,1:3),c,0);solver.node_collision_count=nnz(gap<=0);solver.minimum_node_separation=min(gap);
  solver.success=solver.native_converged&&solver.maximum_dynamics_residual<1e-6&&solver.maximum_corner_residual<1e-6&&safe&&solver.peak_jerk<=o.jerk+1e-6&&solver.peak_curvature_rate<=o.kappaDot+1e-6;
  if solver.native_converged&&~safe,solver.message=[solver.message,' Full-body node collision check failed.'];end
  native=struct('states',q(:,1:5),'controls',q(:,6:7),'corners',corners,'tf',tf);
  native.jerk=der(:,6)/h;native.step=h;
  trajectory=struct('t',linspace(0,tf,N)','x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,4),'phi',q(:,5),'a',q(:,6),'omega',q(:,7));
 else,solver.message='Invalid solver output.';end
end
end
function writeVector(f,name,x)
fprintf(f,'param %s:=\n',name);fprintf(f,'%d %.17g\n',[(1:numel(x))' x(:)]');fprintf(f,';\n');
end

