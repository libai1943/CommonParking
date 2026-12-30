function SmokePlanners()
% Exercise each planner in a separate smoke-test run directory.
root=SetupCommonParking();addpath(fullfile(root,'tests'));
test_trial_seeds();
roster=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
folder=getenv('COMMONPARKING_RUN');assert(isfolder(folder));
for i=1:numel(roster)
    name=roster(i).planner;
    result=RunRawPlanner(name,3,1,fullfile(folder,'native'));
    fprintf('Case 3, trial 1: %d/%d %s %s\n',i,numel(roster),name,result.status.code);
end
ExportBatch(folder);
end
