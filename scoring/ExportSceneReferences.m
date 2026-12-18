function ExportSceneReferences(indexFile,outputFolder)
SetupCommonParking();cp.Budget('stop');
addpath(fullfile(fileparts(mfilename('fullpath')),'evaluation_timing'),'-begin');
if ~isfolder(outputFolder),mkdir(outputFolder);end
AuditEvaluationClocks(fullfile(outputFolder,'clock_preflight'));
cache=fullfile(outputFolder,'reference_cache');if ~isfolder(cache),mkdir(cache);end
items=jsondecode(fileread(indexFile));
for k=1:numel(items)
 item=items(k);recordKey=sprintf('%s_%02d_%02d',item.planner,item.case_id,item.trial);
 if isfield(item,'record_key'),recordKey=item.record_key;end
 target=fullfile(outputFolder,[recordKey '.json']);
 % Rebuild the lightweight receipt from the original output every time.
 % Reference geometry/timing remains content-addressed below, so changes
 % to scoring policy never require a new native planning call.
 s=load(item.source_file,'result');r=s.result;c=LoadCase(r.case_id);
 % Preserve an exact native HCR geometry when it is available in legacy raw
 % diagnostics. Newly measured HCR paths carry these controls themselves.
 if strcmp(r.planner,'BiRRT_HCR')&&strcmp(r.kind,'path')&&~isempty(r.path)&&~isfield(r.path,'native_curvature')&&isfield(r,'diagnostics')&&isfield(r.diagnostics,'controls')&&isfield(r.diagnostics,'start')&&~isempty(r.diagnostics.controls)
  r.path.native_curvature=struct('type','hcr','start',r.diagnostics.start,'controls',r.diagnostics.controls);
 end
 assert(isfield(r,'solver_stage_s')&&isfield(r,'seed_search_s'),'Use a timed native result with a recorded initialization and solver stage.');
 if ~isfield(r,'guidance_s'),assert(~strcmp(r.planner,'HJBA'),'A complete HJBA timing record is required.');r.guidance_s=0;end
 assert(abs(r.computation_time_s-r.solver_stage_s-r.seed_search_s-r.guidance_s)<1e-8,'Inconsistent planning time.');
 withinBudget=r.solver_stage_s<=100;
 row=struct('planner',r.planner,'case_id',r.case_id,'trial',item.trial,'seed',item.seed, ...
 'planning_s',r.computation_time_s,'guidance_s',r.guidance_s,'solver_stage_s',r.solver_stage_s,'seed_search_s',r.seed_search_s, ...
 'source_file',item.source_file,'native_status',r.status, ...
 'success',logical(r.status.success)&&withinBudget,'failure_reason','','reference_file','');
 nativeOverride=false;
 % The solver flag establishes convergence. The common evaluator then
 % checks all submitted configurations and the remaining eligibility rules.
 if strcmp(r.planner,'TriangleArea')&&isfield(r,'solver')&&isfield(r.solver,'native_converged')
  nativeOverride=logical(r.solver.native_converged);
 elseif strcmp(r.planner,'PointPotentialOCP')&&isfield(r,'solver')&&isfield(r.solver,'success')
  nativeOverride=logical(r.solver.success);
  if isfield(r.solver,'flag'),nativeOverride=isnumeric(r.solver.flag)&&isscalar(r.solver.flag)&&r.solver.flag>0;end
 end
 if nativeOverride
  row.success=withinBudget;row.native_completion_rule='Native NLP converged. The common evaluator checks submitted poses before scoring.';
 end
 if isfield(r,'solver')
  if isfield(r.solver,'success')&&~r.solver.success&&~nativeOverride,row.success=false;row.failure_reason='Native solver success flag is false.';end
  if isfield(r.solver,'exitflag')&&isnumeric(r.solver.exitflag)&&any(r.solver.exitflag<=0),row.success=false;row.failure_reason='Native optimizer exitflag is not successful.';end
  if isfield(r.solver,'solve_result_num')&&isnumeric(r.solver.solve_result_num)&&any(r.solver.solve_result_num>=100),row.success=false;row.failure_reason='Native NLP solve_result_num is not successful.';end
 end
 if isfield(r,'diagnostics')&&isfield(r.diagnostics,'selected_candidate_solver')
  selected=r.diagnostics.selected_candidate_solver;
  if isfield(selected,'success')&&~selected.success,row.success=false;row.failure_reason='The solver flag associated with the returned candidate is not successful.';end
  if isfield(selected,'solve_result_num')&&any(selected.solve_result_num>=100),row.success=false;row.failure_reason='The returned candidate has no successful native NLP termination.';end
  if isfield(selected,'exitflag')&&any(selected.exitflag<=0),row.success=false;row.failure_reason='The returned candidate has no positive native optimizer exitflag.';end
 end
 if strcmp(r.planner,'TEB')&&~tebProgress(r)
  row.success=false;row.failure_reason='No accepted native LM update or native stationary termination was recorded.';
 end
 if row.success&&isfield(r,'diagnostics')
  if isfield(r.diagnostics,'native_time_law')&&isfield(r.diagnostics.native_time_law,'maximum_abs_steering')
   if r.diagnostics.native_time_law.maximum_abs_steering>c.vehicle.phimax+.001,row.success=false;row.failure_reason='Native polynomial steering exceeds the unchanged vehicle bound.';end
  end
  if strcmp(r.planner,'BOMP')&&isfield(r.diagnostics,'native')&&isfield(r.diagnostics.native,'states_controls')
   n=r.diagnostics.native;[~,~,~,bary]=cp.LegendreLobatto(numel(n.nodes));fine=cp.BarycentricInterpolate(n.nodes,bary,n.states_controls,linspace(-1,1,100001)');
   if max(abs(fine(:,4)))>c.vehicle.phimax+.001||max(abs(fine(:,5)))>c.vehicle.vmax+.001,row.success=false;row.failure_reason='Native continuous polynomial exceeds the unchanged steering/speed bounds.';end
  end
 end
 if ~row.success
  if isempty(row.failure_reason),row.failure_reason=r.status.message;end
 elseif isempty(r.(r.kind))
  row.success=false;row.failure_reason='Native success without a complete output.';
 else
  try
   if strcmp(r.kind,'path')
    p=r.path;boundary=[p.x(1),p.y(1),p.theta(1);p.x(end),p.y(end),p.theta(end)];
    maxPhi=max(abs(p.phi));
    if isfield(p,'native_curvature')
     controls=p.native_curvature.controls;L=abs(controls(:,1));rho=zeros(size(L));if size(controls,2)==4,rho=controls(:,4);end
     kEnd=controls(:,2)+L.*controls(:,3)+.5*L.^2.*rho;kCandidates=[controls(:,2);kEnd];
     vertex=-controls(:,3)./rho;inside=isfinite(vertex)&vertex>0&vertex<L;
     kCandidates=[kCandidates;controls(inside,2)+vertex(inside).*controls(inside,3)+.5*rho(inside).*vertex(inside).^2];
     maxPhi=max(maxPhi,max(abs(atan(c.vehicle.lw*kCandidates))));
    elseif isfield(p,'geometry')&&strcmp(p.geometry.type,'piecewise_circular')
     maxPhi=max(maxPhi,max(abs(atan(c.vehicle.lw*p.geometry.primitives(:,2)))));
    end
    if maxPhi>c.vehicle.phimax+.001
     row.success=false;row.failure_reason='Native path geometry exceeds the unchanged physical steering bound.';write(target,row);continue;
    end
    expected=[c.task.x0 c.task.y0 c.task.theta0;c.task.xf c.task.yf c.task.thetaf];
    error=boundary-expected;error(:,3)=atan2(sin(error(:,3)),cos(error(:,3)));
    if ~(all(abs(error(:,1:2))<=.05+1e-8,'all')&&all(abs(error(:,3))<=pi/180+1e-8))
     row.success=false;row.failure_reason='Native path does not reach the prescribed start/goal pose.';write(target,row);continue;
    end
   end
   contract=[char(r.planner),fileread(which('cp.GearRunTiming')),fileread(which('hacg.Profile')),fileread(which('cpe.MakeReference')),fileread(which('cpe.CircularPathClock')),fileread(which('parking.StoppedSteeringTiming')),fileread(which('parking.SampledCurvatureTiming')),fileread(which('parking.CurvatureTiming'))];
   raw=r.(r.kind);md=java.security.MessageDigest.getInstance('SHA-256');md.update(getByteStreamFromArray(struct('kind',r.kind,'raw',raw,'caseData',c,'reference_engine',contract)));digest=typecast(md.digest(),'uint8');key=lower(reshape(dec2hex(digest,2)',1,[]));
   refFile=fullfile(cache,[key '.mat']);
   if ~isfile(refFile)
    ref=cpe.MakeReference(r,c);
    assert(isfinite(ref.tf)&&ref.tf>0,'Invalid reference duration.');
    if strcmp(ref.kind,'trajectory')
     q=ref.data;q.theta=unwrap(q.theta)+ref.heading_offset;
    else
     t=unique([linspace(0,ref.tf,max(30001,ceil(ref.tf/.01)+1))';ref.times(:)]);
     q=cpe.ReferenceAt(ref,t,c.vehicle);
     q.a=gradient(q.v,q.t);q.omega=gradient(q.phi,q.t);
    end
    caseData=c;save(refFile,'q','raw','caseData','-v7');
   end
   row.reference_file=refFile;row.kind=r.kind;
  catch problem
   row.success=false;row.reference_conversion_error=true;row.failure_reason=['Reference conversion requires correction: ',problem.message];
   row.reference_conversion_error_report=getReport(problem,'extended','hyperlinks','off');
  end
 end
 write(target,row);if mod(k,100)==0,fprintf('EXPORTED %d/%d\n',k,numel(items));end
end
end
function yes=tebProgress(r)
yes=false;
if isfield(r,'solver')
 s=r.solver;
 if isfield(s,'accepted_lm_steps'),yes=yes||s.accepted_lm_steps>0;end
 if isfield(s,'convergence_certificate'),yes=yes||s.convergence_certificate;end
end
if ~yes&&isfield(r,'diagnostics')&&isfield(r.diagnostics,'cycles')
 for k=1:numel(r.diagnostics.cycles)
  e=r.diagnostics.cycles{k};if ~isstruct(e)||~isfield(e,'stages'),continue;end
  for j=1:numel(e.stages)
   s=e.stages{j};if isempty(s)||~isstruct(s),continue;end
   if isfield(s,'accepted_steps')&&s.accepted_steps>0,yes=true;end
   if isfield(s,'converged')&&s.converged,yes=true;end
  end
 end
end
end
function write(file,row)
 f=fopen(file,'w','n','UTF-8');fprintf(f,'%s',jsonencode(row));fclose(f);
end
