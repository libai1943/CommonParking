function result = RunPlanner(plannerName,caseId)
%RUNPLANNER Solve exactly one case, with settings owned by the selected planner.
% result = RunPlanner('HA_CG',1)
arguments
    plannerName (1,1) string
    caseId (1,1) double {mustBeInteger,mustBeInRange(caseId,1,12)}
end
SetupCommonParking();
caseData = LoadCase(caseId);
root=fileparts(mfilename('fullpath'));
if isempty(getenv('COMMONPARKING_SHARED_SEEDS'))
 setenv('COMMONPARKING_SHARED_SEEDS',fullfile(root,'data','shared_seeds'));
end
if isempty(getenv('COMMONPARKING_HJBA_GUIDANCE'))
 setenv('COMMONPARKING_HJBA_GUIDANCE',fullfile(root,'data','hjba_guidance'));
end
if strcmpi(plannerName,'HJBA')&&isempty(gcp('nocreate'))
 cluster=parcluster('Processes');parpool(cluster,min(8,cluster.NumWorkers));
end
cp.Budget('start',5);cleanup=onCleanup(@()cp.Budget('stop'));started=tic;
result = cp.SolveCase(plannerName,caseData);
result.computation_time_s = toc(started);
result.diagnostics.budget_ms=5000;
if result.computation_time_s>5
 result.diagnostics.status_before_budget=result.status;
 result.status=struct('success',false,'code','planning_deadline_exceeded', ...
  'message','No accepted output returned within the 5000 ms planning budget.');
end
end
