function [result,receipt] = RunAndExport(planner,caseId,trial,outputFolder)
% One common entry to run a planner and prepare a scoring receipt.
arguments
    planner (1,1) string
    caseId (1,1) double {mustBeInteger,mustBeInRange(caseId,1,12)}
    trial (1,1) double {mustBeInteger,mustBeInRange(trial,1,30)} = 1
    outputFolder (1,1) string = "runs"
end
SetupCommonParking();
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'scoring'));
folder = char(java.io.File(char(outputFolder)).getCanonicalPath());
[result,meta] = RunRawPlanner(planner,caseId,trial,fullfile(folder,'native'));
key = sprintf('%s_%02d_%02d',meta.planner,caseId,trial);
job = struct('planner',meta.planner,'case_id',caseId,'trial',trial,'seed',meta.seed, ...
    'source_file',fullfile(folder,'native',[key '.mat']));
index = fullfile(folder,[key '.job.json']);
f = fopen(index,'w','n','UTF-8');
assert(f>=0,'Cannot open job file.');
closer = onCleanup(@()fclose(f));
fprintf(f,'%s',jsonencode(job));
clear closer
out = fullfile(folder,'receipts');
ExportSceneReferences(index,out);
receipt = fullfile(out,[key '.json']);
fprintf('Scoring receipt: %s\n',receipt);
end
