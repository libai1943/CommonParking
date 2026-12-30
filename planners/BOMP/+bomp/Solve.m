function [trajectory,solver,native] = Solve(c,options)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=options.nodes;v=c.vehicle;polygons=parking.PolygonData(c);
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
reserve=1;if isfield(options,'controlReserve'),reserve=options.controlReserve;end;assert(reserve>0&&reserve<=1);
names={'N','C','M','lw','vmax','phimax','wmax','delta','max_time','amax'};
values=[N C M v.lw reserve*v.vmax reserve*v.phimax reserve*v.wmax options.safetyPseudodistance options.maxTime reserve*v.amax];
d=struct();
for j=1:numel(names),d.(names{j})=values(j);end
d.I=cp.NlpArray(I,[1 1]);d.ID=cp.NlpArray(ID,[1 1]);d.D=cp.NlpArray(D,[1 1]);
d.tau=cp.NlpArray(tau);d.weight=cp.NlpArray(weight);d.NV=cp.NlpArray(counts);
d.boundary=cp.NlpArray([t.x0 t.y0 t.theta0 t.xf t.yf goalTheta]);
d.body=cp.NlpArray(body,[1 1]);
obstacle=zeros(M,max(counts),2);
for m=1:M
    obstacle(m,1:counts(m),:)=reshape(polygons.vertices{m},1,counts(m),2);
end
d.obstacle=cp.NlpArray(obstacle,[1 1 1]);
% Cold-start polynomial nodes all use the starting pose.
start=struct('tf',options.initialTime);
if ~isempty(seed)
 start.tf=seed.t(end);times=(tau+1)*seed.t(end)/2;
 names={'x','y','theta','phi','v','omega'};
 for k=1:numel(names)
  key=names{k};start.(key)=cp.NlpArray(interp1(seed.t,seed.(key),times,'linear'));
 end
 if isfield(options,'separationWarmStart')&&options.separationWarmStart
  xyz=zeros(N,3);for k=1:3,key={'x','y','theta'};xyz(:,k)=interp1(seed.t,seed.(key{k}),(tau+1)*seed.t(end)/2,'linear');end
  xyz=I*xyz;
  start=cp.NlpColumns(start,'xc yc tc',xyz);
  nu=zeros(C,M,3);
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
    nu(i,m,:)=reshape(dual,1,1,3);
   end
  end
  start.nu=cp.NlpArray(nu,[1 1 1]);
 end
end
opt=struct('tol',1e-7,'acceptable_tol',1e-6,'constr_viol_tol',1e-7,'acceptable_constr_viol_tol',1e-6,...
    'compl_inf_tol',1e-4,'acceptable_compl_inf_tol',1e-4,'dual_inf_tol',1,'acceptable_dual_inf_tol',1,...
    'max_iter',options.maxIterations,'max_cpu_time',options.maxCpuSeconds,'print_level',5,...
    'mu_strategy','adaptive','bound_relax_factor',0);
out=struct('cost','tf cost','candidate','x y theta phi v omega','equality_dual','nu');
stage=struct('save','restart');
old=pwd;restore=onCleanup(@()cd(old));cd(folder);
trajectory=[];native=struct();history=cell(0,1);previous=NaN;converged=false;
solver=struct('success',false,'solve_result_num',NaN,'message','','working_directory',folder);
for iteration=1:numel(options.epsilon)
    relaxation=options.epsilon(iteration);
    d.epsilon=relaxation;
    if iteration>1,stage.load='restart';end
    [process,log]=cp.RunNlp('BOMP','model',folder,d,start,opt,out,100,stage);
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
