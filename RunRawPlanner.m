function [result,row]=RunRawPlanner(planner,caseId,trial,outputDir)
% Run one prescribed trial. Only native outputs are produced here.
arguments
 planner (1,1) string
 caseId (1,1) double {mustBeInteger,mustBeInRange(caseId,1,12)}
 trial (1,1) double {mustBeInteger,mustBeInRange(trial,1,30)} = 1
 outputDir (1,1) string = ""
end
root=SetupCommonParking();registry=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
if strcmpi(planner,"HA*+CG"),planner="HA_CG";end
idx=find(strcmpi({registry.planner},planner));assert(isscalar(idx),'Unknown planner. Use the protocol registry.');
name=registry(idx).planner;
assert(trial<=registry(idx).trials,'Trial number exceeds the frozen repeat count for this planner.');
if strlength(outputDir)>0
 if ~isfolder(outputDir),mkdir(outputDir);end
 stem=fullfile(char(outputDir),sprintf('%s_%02d_%02d',name,caseId,trial));
 assert(~isfile([stem '.json'])&&~isfile([stem '.mat']),'This trial already exists. Select a new output directory.');
end
seed=261210000+100*caseId+trial;
if strlength(outputDir)>0 && isempty(getenv('COMMONPARKING_PLANNER_SHA256'))
 python=getenv('COMMONPARKING_PYTHON');
 if isempty(python),python='python';end
 [code,txt]=system(sprintf('"%s" -B "%s"',python,fullfile(root,'protocol','source_manifest.py')));assert(code==0,txt);
 src=jsondecode(txt);sourceHash=src.planners.(name);manifestHash=src.manifest;configId='live-stage-v1';
else
 sourceHash=getenv('COMMONPARKING_PLANNER_SHA256');manifestHash=getenv('COMMONPARKING_MANIFEST_SHA256');configId=getenv('COMMONPARKING_CONFIGURATION_ID');
end
priorThreads=maxNumCompThreads(1);
restoreThreads=onCleanup(@()maxNumCompThreads(priorThreads));
result=RunPlanner(name,caseId,trial);
assert(strcmp(result.planner,name)&&result.case_id==caseId,'Native planner identity mismatch.');
assert(result.trial_seed==seed);
row=struct('stage_kind',result.diagnostics.stages.kind,'planner_source_sha256',sourceHash,'planner',name,'case_id',caseId,'trial',trial,'seed',seed,'budget_ms',100000, ...
 'solver_stage_s',result.solver_stage_s,'seed_search_s',result.seed_search_s, ...
 'guidance_s',result.guidance_s,'planning_wall_s',result.computation_time_s,'planner_status',result.status,'has_output',~isempty(result.(result.kind)), ...
 'configuration_id',configId,'frozen_manifest_sha256',manifestHash);
if strlength(outputDir)>0
 save([stem '.mat'],'result','-v7');
 addpath(fullfile(root,'scoring'));
 row.serialized_mat_sha256=FreshFileHash([stem '.mat']);
 tmp=[stem '.json.tmp'];fid=fopen(tmp,'w','n','UTF-8');assert(fid>=0,'Cannot write trial metadata.');
 closer=onCleanup(@()fclose(fid));fprintf(fid,'%s',jsonencode(row));clear closer
 movefile(tmp,[stem '.json']);
end
end
