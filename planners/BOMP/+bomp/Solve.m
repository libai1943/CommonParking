function [trajectory,solver,native] = Solve(c,options)
cp.Budget('check');
runtime=cp.AmplRuntime();folder=cp.RuntimeDirectory();root=fileparts(fileparts(mfilename('fullpath')));
copyfile(fullfile(root,'model.mod'),folder);N=options.nodes;v=c.vehicle;polygons=parking.PolygonData(c);
seed=[];
if isfield(options,'warmStart')&&options.warmStart
 search=hacg.Config();raw=cp.InitialSearch(c,search.search);
 if raw.success,seed=cp.OptimizationSeed(c,raw,max(3001,N));end
end
[tau,D,weight,barycentric]=cp.LegendreLobatto(N);C=options.constraintNodes;
I=cp.BarycentricInterpolate(tau,barycentric,eye(N),linspace(-1,1,C)');ID=I*D;M=polygons.count;counts=cellfun(@(p)size(p,1),polygons.vertices);
collisionVehicle=v;if isfield(options,'collisionMargin'),margin=options.collisionMargin;assert(margin>=0);collisionVehicle.lf=v.lf+margin;collisionVehicle.lr=v.lr+margin;collisionVehicle.lb=v.lb+2*margin;end
body=[collisionVehicle.lw+collisionVehicle.lf collisionVehicle.lb/2;collisionVehicle.lw+collisionVehicle.lf -collisionVehicle.lb/2;-collisionVehicle.lr -collisionVehicle.lb/2;-collisionVehicle.lr collisionVehicle.lb/2];
t=c.task;goalTheta=t.theta0+atan2(sin(t.thetaf-t.theta0),cos(t.thetaf-t.theta0));
f=fopen(fullfile(folder,'data.dat'),'w');closer=onCleanup(@()fclose(f));
reserve=1;if isfield(options,'controlReserve'),reserve=options.controlReserve;end;assert(reserve>0&&reserve<=1);
names={'N','C','M','lw','vmax','phimax','wmax','delta','max_time','amax'};
values=[N C M v.lw reserve*v.vmax reserve*v.phimax reserve*v.wmax options.safetyPseudodistance options.maxTime reserve*v.amax];
for j=1:numel(names),fprintf(f,'param %s:=%.17g;\n',names{j},values(j));end
writeMatrix(f,'I',I);writeMatrix(f,'ID',ID);
writeVector(f,'tau',tau);writeVector(f,'weight',weight);writeVector(f,'NV',counts);
writeVector(f,'boundary',[t.x0 t.y0 t.theta0 t.xf t.yf goalTheta]);
fprintf(f,'param D: ');fprintf(f,'%d ',1:N);fprintf(f,':=\n');
fprintf(f,['%d',repmat(' %.17g',1,N),'\n'],[(1:N)' D]');fprintf(f,';\n');
fprintf(f,'param body: 1 2 :=\n');fprintf(f,'%d %.17g %.17g\n',[(1:4)' body]');fprintf(f,';\nparam obstacle:=\n');
for m=1:M,for j=1:counts(m),for k=1:2,fprintf(f,'%d %d %d %.17g\n',m,j,k,polygons.vertices{m}(j,k));end,end,end
fprintf(f,';\n');clear closer;
f=fopen(fullfile(folder,'initial.run'),'w');closer=onCleanup(@()fclose(f));
fprintf(f,'let tf:=%.17g;\n',options.initialTime);
fprintf(f,'let {i in 1..N} x[i]:=%.17g;\nlet {i in 1..N} y[i]:=%.17g;\nlet {i in 1..N} theta[i]:=%.17g;\n',t.x0,t.y0,t.theta0);
% All other variables default to zero, as in the paper's Section 4.1.
if ~isempty(seed)
 fprintf(f,'let tf:=%.17g;\n',seed.t(end));times=(tau+1)*seed.t(end)/2;
 names={'x','y','theta','phi','v','omega'};
 for k=1:numel(names)
  key=names{k};values=interp1(seed.t,seed.(key),times,'linear');
  fprintf(f,['let ',key,'[%d]:=%.17g;\n'],[(1:N)' values]');
 end
 if isfield(options,'separationWarmStart')&&options.separationWarmStart
  xyz=zeros(N,3);for k=1:3,key={'x','y','theta'};xyz(:,k)=interp1(seed.t,seed.(key{k}),(tau+1)*seed.t(end)/2,'linear');end
  xyz=I*xyz;
  for index=1:3
   coordinates={'xc','yc','tc'};
   fprintf(f,['let ',coordinates{index},'[%d]:=%.17g;\n'],[(1:C)' xyz(:,index)]');
  end
  for i=1:C
   cp.Budget('check');
   B=body*[cos(xyz(i,3)) sin(xyz(i,3));-sin(xyz(i,3)) cos(xyz(i,3))]+xyz(i,1:2);
   for m=1:M
    corners=polygons.vertices{m};edges=B([2:4 1],:)-B;
    normals=[-polygons.A{m};[edges(:,2),-edges(:,1)]./vecnorm(edges,2,2)];
    near=min(corners*normals',[],1);far=max(B*normals',[],1);
    [~,selected]=max(near-far);
    dual=[normals(selected,:) -.5*(near(selected)+far(selected))];
    dual=dual*.75/max(abs(dual));
    fprintf(f,'let nu[%d,%d,%d]:=%.17g;\n',[repmat(i,3,1),repmat(m,3,1),(1:3)',dual']');
   end
  end
 end
end
clear closer;old=pwd;restore=onCleanup(@()cd(old));cd(folder);
trajectory=[];native=struct();history=cell(0,1);previous=NaN;converged=false;
solver=struct('success',false,'solve_result_num',NaN,'message','','working_directory',folder);
for iteration=1:numel(options.epsilon)
    relaxation=options.epsilon(iteration);
    f=fopen('solve.run','w');closer=onCleanup(@()fclose(f));
    fprintf(f,'reset;model model.mod;data data.dat;let epsilon:=%.17g;\n',relaxation);
    if iteration==1,fprintf(f,'include initial.run;\n');else,fprintf(f,'include restart.run;\n');end
    fprintf(f,'option solver "%s";\n',strrep(runtime.ipopt,'\','/'));
    fprintf(f,['option ipopt_options "tol=1e-7 acceptable_tol=1e-6 constr_viol_tol=1e-7 acceptable_constr_viol_tol=1e-6 ', ...
        'compl_inf_tol=1e-4 acceptable_compl_inf_tol=1e-4 dual_inf_tol=1 acceptable_dual_inf_tol=1 ', ...
        'max_iter=%d max_cpu_time=%.9g print_level=5 mu_strategy=adaptive linear_solver=ma57 bound_relax_factor=0";\n'],options.maxIterations,options.maxCpuSeconds);
    fprintf(f,'solve;\nprintf "%%d\\n%%s\\n%%s\\n",solve_result_num,solve_result,solve_message > "status.txt";\n');
    fprintf(f,'printf "%%.17g %%.17g\\n",tf,cost > "cost.txt";\n');
    fprintf(f,'printf {i in 1..N} "%%.17g %%.17g %%.17g %%.17g %%.17g %%.17g\\n",x[i],y[i],theta[i],phi[i],v[i],omega[i] > "candidate.txt";\n');
    fprintf(f,'printf {i in 1..C,m in 1..M,k in 1..3} "%%.17g\\n",nu[i,m,k] > "equality_dual.txt";\n');
    fprintf(f,'printf "let tf:=%%.17g;\\n",tf > "restart.run";\n');
    for key={'x','y','theta','phi','v','omega'}
        name=key{1};fprintf(f,['printf {i in 1..N} "let ',name,'[%%d]:=%%.17g;\\n",i,',name,'[i] >> "restart.run";\n']);
    end
    for key={'xc','yc','tc'}
        name=key{1};fprintf(f,['printf {i in 1..C} "let ',name,'[%%d]:=%%.17g;\\n",i,',name,'[i] >> "restart.run";\n']);
    end
    fprintf(f,'printf {i in 1..C,m in 1..M,k in 1..3} "let nu[%%d,%%d,%%d]:=%%.17g;\\n",i,m,k,nu[i,m,k] >> "restart.run";\n');clear closer;
    [process,log]=cp.RunAmpl(runtime,folder,'solve.run',2*options.maxCpuSeconds+30);
    f=fopen(sprintf('solver_%d.log',iteration),'w');fprintf(f,'%s',log);fclose(f);
    entry=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'epsilon',relaxation,'message',log);
    if isfile('status.txt')
        lines=splitlines(string(fileread('status.txt')));entry.solve_result_num=str2double(lines(1));entry.message=char(join(lines(2:end),newline));
        entry.success=process==0&&entry.solve_result_num>=0&&entry.solve_result_num<100&&strcmp(lines(2),'solved');
    end
    if process==0&&isfile('candidate.txt')&&isfile('cost.txt')&&isfile('equality_dual.txt')
        z=readmatrix('candidate.txt','FileType','text');cost=readmatrix('cost.txt','FileType','text');
        nu=readmatrix('equality_dual.txt','FileType','text');
        if isequal(size(z),[N 6])&&numel(cost)==2&&isreal(z)&&isreal(cost)&&all(isfinite(z),'all')&&all(isfinite(cost)) ...
                &&cost(1)>0&&isequal(size(nu),[C*M*3 1])&&isreal(nu)&&all(isfinite(nu))
            tf=cost(1);entry.objective=cost(2);entry.objective_relative_change=abs(cost(2)-previous)/(1+abs(previous));
            native=struct('states_controls',z,'equality_dual',nu,'tf',tf, ...
                'nodes',tau,'D',D,'quadrature_weights',weight,'epsilon',relaxation);
            % Expose the global polynomials, not linear chords through 15 nodes.
            time=unique([linspace(0,tf,max(2,ceil(tf/options.outputStep)+1))';(tau+1)*tf/2]);
            q=cp.BarycentricInterpolate(tau,barycentric,z,2*time/tf-1);
            acceleration=cp.BarycentricInterpolate(tau,barycentric,2/tf*D*z(:,5),2*time/tf-1);
            trajectory=struct('t',time,'x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,5),'phi',q(:,4),'a',acceleration,'omega',q(:,6));
            converged=entry.success&&iteration>1&&entry.objective_relative_change<=options.objectiveTolerance;
            previous=cost(2);
        else,entry.success=false;entry.message='Invalid solver output.';end
    else,entry.success=false;entry.message=[entry.message,' Complete solver output missing.'];end
    history{end+1}=entry; %#ok<AGROW>
    solver.solve_result_num=entry.solve_result_num;solver.message=entry.message;
    allowInexact=isfield(options,'inexactContinuation')&&options.inexactContinuation&&~isempty(trajectory)&&entry.process_exit_code==0&&ismember(entry.solve_result_num,[400 401]);
    if (~entry.success&&~allowInexact)||converged,break;end
end
solver.success=converged;solver.iterations=numel(history);solver.attempts=history;
solver.converged_objective=converged;solver.final_epsilon=options.epsilon(numel(history));
if converged,solver.message='Native pseudospectral NLP solved; Algorithm 1 objective-change criterion satisfied.';
elseif entry.success,solver.message='Native NLP solved, but objective-change criterion was not reached within the relaxation sequence.';end
end
function writeVector(f,name,x)
fprintf(f,'param %s:=\n',name);fprintf(f,'%d %.17g\n',[(1:numel(x))' x(:)]');fprintf(f,';\n');
end

function writeMatrix(f,name,z)
fprintf(f,'param %s: ',name);fprintf(f,'%d ',1:size(z,2));fprintf(f,':=\n');
fprintf(f,['%d',repmat(' %.17g',1,size(z,2)),'\n'],[(1:size(z,1))' z]');fprintf(f,';\n');
end
