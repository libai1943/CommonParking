function result=RunPlanner(plannerName,caseId,trial)
arguments
 plannerName (1,1) string
 caseId (1,1) double {mustBeInteger,mustBeInRange(caseId,1,12)}
 trial (1,1) double {mustBeInteger,mustBeInRange(trial,1,30)} = 1
end
SetupCommonParking();c=LoadCase(caseId);root=fileparts(mfilename('fullpath'));
cp.SeedClock('reset');
if strcmpi(plannerName,'HOPE')
 result=hopeadapter.Plan(c,trial);
 result.solver_stage_s=result.computation_time_s;result.seed_search_s=0;result.guidance_s=0;
 return
end
if isempty(getenv('COMMONPARKING_SHARED_SEEDS')),setenv('COMMONPARKING_SHARED_SEEDS',fullfile(root,'data','shared_seeds_1cm'));end
if isempty(getenv('COMMONPARKING_HJBA_GUIDANCE')),setenv('COMMONPARKING_HJBA_GUIDANCE',fullfile(root,'data','hjba_guidance_1cm'));end
if strcmpi(plannerName,'HJBA')&&isempty(gcp('nocreate')),cluster=parcluster('Processes');parpool(cluster,min(8,cluster.NumWorkers));end
cp.Incumbent('clear');cp.Budget('start',100);cleanup=onCleanup(@()cp.Budget('stop'));clock=tic;
result=cp.SolveCase(plannerName,c);
file=getenv('COMMONPARKING_TUNING');if isempty(file),file=fullfile(root,'protocol','selected_settings.json');end
if strcmp(result.kind,'path')&&~isempty(result.path)&&~isempty(file)&&isfile(file)
 settings=jsondecode(fileread(file));name=char(result.planner);
 if isfield(settings,name)&&isfield(settings.(name),'referenceMode'),result.path.reference_mode=settings.(name).referenceMode;end
 if isfield(settings,name)&&isfield(settings.(name),'referenceSpeedCap')
  cap=settings.(name).referenceSpeedCap;assert(cap>0&&cap<=c.vehicle.vmax);
  result.path.reference_speed_cap_m_s=cap;
 end
end
result.solver_stage_s=toc(clock);
result.seed_search_s=cp.SeedClock('read');
result.guidance_s=0;
if strcmp(result.planner,'HJBA'),result.guidance_s=result.seed_search_s;result.seed_search_s=0;end
result.computation_time_s=result.solver_stage_s+result.seed_search_s+result.guidance_s;
result.diagnostics.budget=cp.Budget('info');result.diagnostics.budget_ms=100000;
if result.solver_stage_s>100
 result.diagnostics.status_before_budget=result.status;
 result.status=struct('success',false,'code','planning_deadline_exceeded','message','Solver stage exceeded 100 seconds.');
end
end
