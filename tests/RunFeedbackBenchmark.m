function summary=RunFeedbackBenchmark()
% Run all 12 frozen cases through the unchanged common execution evaluator.
root=SetupCommonParking();folder=fullfile(root,'results','FeedbackParking');
if ~isfolder(folder),mkdir(folder);end
records=cell(12,1);
for id=1:12
    caseData=LoadCase(id);result=RunPlanner('FeedbackParking',id);
    evaluation=EvaluateResult(result,caseData);metrics=evaluation.metrics;
    evaluationStatus=rmfield(evaluation,{'metrics','debug'});
    save(fullfile(folder,sprintf('Case%02d.mat',id)),'result','metrics','evaluationStatus','evaluation','-v7');
    entry=struct('case_id',id,'planner_success',result.status.success, ...
        'computation_time_s',result.computation_time_s,'evaluation_success',evaluation.success, ...
        'code',evaluation.code,'message',evaluation.message,'metrics',metrics, ...
        'native_code',result.status.code,'native_message',result.status.message, ...
        'terminal_error',[],'integration',struct(),'reference_time',[], ...
        'time_upper_bound_active',false);
    if isfield(evaluation.debug,'terminal_error'),entry.terminal_error=evaluation.debug.terminal_error;end
    if isfield(evaluation.debug,'integration'),entry.integration=evaluation.debug.integration;end
    if isfield(evaluation.debug,'reference')
        entry.reference_time=evaluation.debug.reference.tf;
        if evaluation.success,entry.time_upper_bound_active=metrics.execution_time_s>=3*entry.reference_time*(1-1e-6);end
    end
    records{id}=entry;
    f=fopen(fullfile(folder,'metrics.partial.json'),'w');fprintf(f,'%s',jsonencode(records(1:id),'PrettyPrint',true));fclose(f);
    fprintf('CASE %02d native=%d/%s evaluation=%d/%s terminal=%g collision=%.5g\n',id,result.status.success,result.status.code,evaluation.success,evaluation.code,metrics.terminal_reached,metrics.collision_percent);
end
f=fopen(fullfile(folder,'metrics.json'),'w');fprintf(f,'%s\n',jsonencode(records,'PrettyPrint',true));fclose(f);
delete(fullfile(folder,'metrics.partial.json'));
[~,cpu]=system('powershell -NoProfile -Command "(Get-CimInstance Win32_Processor).Name"');
environment=struct('run_date',char(datetime('now','TimeZone','UTC','Format','yyyy-MM-dd HH:mm:ss z')), ...
    'matlab',version,'architecture',computer,'cpu',strtrim(cpu), ...
    'protocol',BenchmarkConfig(),'runtime',cp.AmplRuntime(), ...
    'trial_policy','One deterministic planner call and one unchanged common evaluation per frozen case. No post-outcome retuning.');
% Runtime paths locate local licenses; do not publish them.
environment=rmfield(environment,'runtime');
f=fopen(fullfile(folder,'environment.json'),'w');fprintf(f,'%s\n',jsonencode(environment,'PrettyPrint',true));fclose(f);
summary=AuditPublishedResults();
f=fopen(fullfile(root,'docs','ARTIFACT_AUDIT.json'),'w');fprintf(f,'%s\n',jsonencode(summary,'PrettyPrint',true));fclose(f);
end
