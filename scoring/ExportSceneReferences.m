function ExportSceneReferences(indexFile,outputFolder)
SetupCommonParking();cp.Budget('stop');
addpath(fullfile(fileparts(mfilename('fullpath')),'evaluation_timing'),'-begin');
if ~isfolder(outputFolder),mkdir(outputFolder);end
% A complete release runs this independent preflight in ExportFreshReceipts.
% Individual exports must not require unrelated planner binaries.
refs=fullfile(outputFolder,'references');if ~isfolder(refs),mkdir(refs);end
if isstruct(indexFile),items=indexFile;else,items=jsondecode(fileread(indexFile));end
for k=1:numel(items)
 item=items(k);recordKey=sprintf('%s_%02d_%02d',item.planner,item.case_id,item.trial);
 if isfield(item,'record_key'),recordKey=item.record_key;end
 target=fullfile(outputFolder,[recordKey '.json']);
 assert(~isfile(target),'Existing receipt: use ExportFreshReceipts for a verified resume.');
 assert(~isempty(regexp(recordKey,'^[A-Za-z0-9_-]+$','once')),'Invalid receipt name.');
 s=load(item.source_file,'result');r=s.result;c=LoadCase(r.case_id);
 assert(strcmp(item.planner,r.planner)&&item.case_id==r.case_id,'Native identity mismatch.');
 if isfield(r,'trial_seed'),assert(r.trial_seed==item.seed,'Native seed differs from the job seed.');end
 assert(isfield(r,'solver_stage_s')&&isfield(r,'seed_search_s'),'Use a timed native result with a recorded initialization and solver stage.');
 assert(isfield(r,'guidance_s'),'A complete stage timing record is required.');
 assert(abs(r.computation_time_s-r.solver_stage_s-r.seed_search_s-r.guidance_s)<1e-8,'Inconsistent planning time.');
 clocks=[r.solver_stage_s,r.seed_search_s,r.guidance_s];
 assert(numel(clocks)==3&&all(isfinite(clocks))&&all(clocks>=0),'Invalid stage durations.');
 withinBudget=all(clocks<=100);
 row=struct('planner',r.planner,'case_id',r.case_id,'trial',item.trial,'seed',item.seed, ...
 'planning_s',r.computation_time_s,'guidance_s',r.guidance_s,'solver_stage_s',r.solver_stage_s,'seed_search_s',r.seed_search_s, ...
 'source_file',item.source_file,'native_status',r.status, ...
 'success',logical(r.status.success)&&withinBudget,'failure_reason','','reference_file','');
 % Native rejection is final. A successful inner solver may not promote
 % a candidate that failed the planner's remaining checks.
 if ~withinBudget
  row.failure_reason='A planning stage exceeded 100 s.';
 end
 if isfield(r,'solver')
  if isfield(r.solver,'success')&&~r.solver.success,row.success=false;row.failure_reason='Native solver success flag is false.';end
  if isfield(r.solver,'native_converged')&&~r.solver.native_converged,row.success=false;row.failure_reason='Native optimization did not converge.';end
  if isfield(r.solver,'exitflag')&&isnumeric(r.solver.exitflag)&&any(r.solver.exitflag<=0),row.success=false;row.failure_reason='Native optimizer exitflag is not successful.';end
  if isfield(r.solver,'solve_result_num')&&isnumeric(r.solver.solve_result_num)&&any(r.solver.solve_result_num>=100),row.success=false;row.failure_reason='Native NLP solve_result_num is not successful.';end
 end
 if isfield(r,'diagnostics')&&isfield(r.diagnostics,'selected_candidate_solver')
  selected=r.diagnostics.selected_candidate_solver;
  if isfield(selected,'success')&&~selected.success,row.success=false;row.failure_reason='The solver flag associated with the returned candidate is not successful.';end
  if isfield(selected,'solve_result_num')&&any(selected.solve_result_num>=100),row.success=false;row.failure_reason='The returned candidate has no successful native NLP termination.';end
  if isfield(selected,'exitflag')&&any(selected.exitflag<=0),row.success=false;row.failure_reason='The returned candidate has no positive native optimizer exitflag.';end
 end
 if row.success&&strcmp(r.planner,'TEB')&&~tebAdmissible(r,c.vehicle)
  row.success=false;row.failure_reason='The submitted band lacks its own accepted update or violates the native vehicle limits.';
 end
 if row.success&&isfield(r,'diagnostics')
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
   % One freshly converted reference per invocation, including when two
   % calls yield identical geometry. Never look up earlier conversions.
   refFile=fullfile(refs,[recordKey '.mat']);
   raw=r.(r.kind);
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
   row.reference_file=refFile;row.kind=r.kind;
  catch problem
   row.success=false;row.reference_conversion_error=true;row.failure_reason=['Reference conversion requires correction: ',problem.message];
   row.reference_conversion_error_report=getReport(problem,'extended','hyperlinks','off');
  end
 end
 write(target,row);if mod(k,100)==0,fprintf('EXPORTED %d/%d\n',k,numel(items));end
end
end
function yes=tebAdmissible(r,v)
% Check the actual exported band. Progress on another topology is irrelevant.
yes=false;
if ~isfield(r,'solver')||~isfield(r,'trajectory')||isempty(r.trajectory),return;end
s=r.solver;
if ~(isfield(s,'accepted_lm_steps')&&s.accepted_lm_steps>0 || ...
     isfield(s,'convergence_certificate')&&s.convergence_certificate),return;end
q=r.trajectory;dt=diff(q.t(:));
if isempty(dt)||any(~isfinite(dt))||any(dt<=0),return;end
tol=1e-3;
yes=all(abs(q.v(:))<=v.vmax+tol)&&all(abs(q.phi(:))<=v.phimax+tol)&& ...
 all(abs(diff(q.v(:))./dt)<=v.amax+tol)&&all(abs(diff(q.phi(:))./dt)<=v.wmax+tol);
end
function write(file,row)
 row.source_sha256=FreshFileHash(row.source_file);
 [folder,key]=fileparts(row.source_file);meta=fullfile(folder,[key '.json']);
 if isfile(meta),row.metadata_sha256=FreshFileHash(meta);end
 if ~isempty(row.reference_file),row.reference_sha256=FreshFileHash(row.reference_file);end
 tmp=[file '.tmp'];f=fopen(tmp,'w','n','UTF-8');assert(f>=0,'Cannot write receipt.');
 closeFile=onCleanup(@()fclose(f));fprintf(f,'%s',jsonencode(row));clear closeFile
 movefile(tmp,file,'f');
end
