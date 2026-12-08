function WarmupFiveSecond(planPath)
SetupCommonParking();maxNumCompThreads(1);plan=jsondecode(fileread(planPath));
for m=1:numel(plan)
 if strcmp(plan(m).planner,'HOPE'),continue;end
 setenv('COMMONPARKING_REPEAT_SEED','261209001');
 result=RunPlanner(plan(m).planner,1);
 fprintf('Warmup %s: %s\n',plan(m).planner,result.status.code);
end
cp.Budget('stop');setenv('COMMONPARKING_REPEAT_SEED','');
end
