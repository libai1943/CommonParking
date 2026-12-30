function result=RunPlanner(plannerName,caseId,trial)
arguments
 plannerName (1,1) string
 caseId (1,1) double {mustBeInteger,mustBeInRange(caseId,1,12)}
 trial (1,1) double {mustBeInteger,mustBeInRange(trial,1,30)} = 1
end
SetupCommonParking();
if strcmpi(plannerName,'HJBA'),hjba.PrepareWorkers();end
[restoreRandom,trialSeed]=cp.BeginTrial(caseId,trial); %#ok<NASGU>
root=fileparts(mfilename('fullpath'));
cp.Incumbent('clear');cp.LiveStage('start');
cleanup=onCleanup(@()cp.Budget('stop'));
c=LoadCase(caseId);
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
stages=cp.LiveStage('info');
result.trial_seed=trialSeed;
result.seed_search_s=stages.first_s*ismember(stages.kind,{'hybrid_search','search'});
result.guidance_s=stages.first_s*strcmp(stages.kind,'guidance');
result.solver_stage_s=stages.solver_s;
result.computation_time_s=stages.total_s;result.diagnostics.stages=stages;
result.diagnostics.budget=cp.Budget('info');result.diagnostics.budget_ms=100000;
if max(stages.first_s,stages.solver_s)>100
 result.diagnostics.status_before_budget=result.status;
 result.status=struct('success',false,'code','planning_deadline_exceeded','message','Individual stage exceeded 100 seconds.');
end
end
