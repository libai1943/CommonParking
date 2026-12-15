function RunReconditioned(planPath,outputDir,mode)
% Generate raw records for the specified planner, case and trial subset.
if nargin<3,mode='plan';end
assert(strcmp(mode,'plan'),'Use the separate scoring pipeline for evaluation.');
SetupCommonParking();plan=jsondecode(fileread(planPath));
if ~isfolder(outputDir),mkdir(outputDir);end
prior=maxNumCompThreads(1);cleanup=onCleanup(@()maxNumCompThreads(prior));
for trial=1:30
 for m=1:numel(plan)
  if trial>plan(m).trials,continue;end
  if isfield(plan(m),'trial_ids')&&~isempty(plan(m).trial_ids)&&~ismember(trial,plan(m).trial_ids),continue;end
  ids=1:12;if isfield(plan(m),'case_ids')&&~isempty(plan(m).case_ids),ids=plan(m).case_ids(:)';end
  for id=ids
   stem=sprintf('%s_%02d_%02d',plan(m).planner,id,trial);
   if isfile(fullfile(outputDir,[stem '.json']))&&isfile(fullfile(outputDir,[stem '.mat'])),continue;end
   result=RunRawPlanner(plan(m).planner,id,trial,outputDir);
   fprintf('PLAN %s: %s, %.3f s\n',stem,result.status.code,result.computation_time_s);
  end
 end
end
end
