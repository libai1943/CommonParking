function RunFiveSecondTrials(planPath,outputDir,mode,partition,partitions)
% Planning and execution assessment are separate, resumable stages.
SetupCommonParking();maxNumCompThreads(1);plan=jsondecode(fileread(planPath));
if ~isfolder(outputDir),mkdir(outputDir);end
if nargin<3,mode='plan';end
if nargin<4,partition=1;partitions=1;end
if strcmp(mode,'plan')
 for trial=1:30
  for m=1:numel(plan)
   if trial>plan(m).trials||strcmp(plan(m).planner,'HOPE'),continue;end
   for caseId=1:12
    stem=sprintf('%s_%02d_%02d',plan(m).planner,caseId,trial);
    matfile=fullfile(outputDir,[stem '.mat']);jsonfile=fullfile(outputDir,[stem '.json']);
    if isfile(jsonfile),continue;end
    seed=261209000+100*caseId+trial;setenv('COMMONPARKING_REPEAT_SEED',num2str(seed));
    heartbeat=struct('planner',plan(m).planner,'case_id',caseId,'trial',trial,'started',char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
    write(fullfile(outputDir,'active.json'),heartbeat);
    result=RunPlanner(plan(m).planner,caseId);
    row=struct('planner',plan(m).planner,'case_id',caseId,'trial',trial,'seed',seed, ...
     'budget_ms',5000,'planning_wall_s',result.computation_time_s,'planner_status',result.status);
    save(matfile,'result','-v7');write(jsonfile,row);
    fprintf('%s: %s, %.3f s\n',stem,result.status.code,result.computation_time_s);
   end
  end
 end
else
 files=dir(fullfile(outputDir,'*.mat'));cp.Budget('stop');
 for index=1:numel(files)
  if mod(index-1,partitions)+1~=partition,continue;end
  f=files(index);
  target=fullfile(outputDir,[erase(f.name,'.mat') '.evaluation.json']);if isfile(target),continue;end
  stored=load(fullfile(f.folder,f.name),'result');r=stored.result;
  e=EvaluateResult(r,LoadCase(r.case_id));err=[];
  if isfield(e.debug,'terminal_error'),err=e.debug.terminal_error;end
  row=struct('planner',r.planner,'case_id',r.case_id,'code',e.code,'message',e.message, ...
   'evaluated',e.success,'metrics',e.metrics,'terminal_error',err);
  write(target,row);fprintf('Evaluated %s: %s\n',f.name,e.code);
 end
end
end
function write(file,row)
tmp=[file '.tmp'];f=fopen(tmp,'w','n','UTF-8');assert(f>=0);fwrite(f,jsonencode(row),'char');fclose(f);movefile(tmp,file,'f');
end
