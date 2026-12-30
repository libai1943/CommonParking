function [restore,seed] = BeginTrial(caseId,trial)
% Install the benchmark stream for direct and batch calls. Keep restore alive
% until the planner returns (also restores state on MATLAB exceptions).
validateattributes(caseId,{'numeric'},{'scalar','integer','>=',1,'<=',12});
validateattributes(trial,{'numeric'},{'scalar','integer','>=',1,'<=',30});
previous=rng;
priorSeed=getenv('COMMONPARKING_REPEAT_SEED');
restore=onCleanup(@()restoreTrial(previous,priorSeed));
seed=261210000+100*double(caseId)+double(trial);
setenv('COMMONPARKING_REPEAT_SEED',sprintf('%d',seed));
rng(seed,'twister');
end

function restoreTrial(previous,priorSeed)
setenv('COMMONPARKING_REPEAT_SEED',priorSeed);
rng(previous);
end
