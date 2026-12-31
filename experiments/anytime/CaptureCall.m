function CaptureCall(folder,name,cid,trial)
% Call from the checkout root. Complete the search before writing any candidate.
folder=char(java.io.File(char(folder)).getCanonicalPath());name=char(name);
assert(isempty(getenv('COMMONPARKING_TUNING')),'Use the registered settings for capture.');
roster=jsondecode(fileread(fullfile(fileparts(mfilename('fullpath')),'roster.json')));
assert(isfield(roster,name),'Unknown frontier planner.');
validateattributes(cid,{'numeric'},{'scalar','integer','>=',1,'<=',12});
validateattributes(trial,{'numeric'},{'scalar','integer','>=',1,'<=',roster.(name)});
root=SetupCommonParking();addpath(fullfile(root,'scoring'));
registry=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
survey=jsondecode(fileread(fullfile(root,'survey','roster.json')));
rep=roster.(name);entry=registry(strcmp({registry.planner},name));
assert(isscalar(entry)&&entry.trials==rep&&survey.(name).repetitions==rep,'Trial registration mismatch.');
assert(~isfolder(folder),'Use a new per-call directory.');mkdir(folder);
cp.Snapshots('begin',name);cleanup=onCleanup(@()cp.Snapshots('clear')); %#ok<NASGU>
done=RunPlanner(name,cid,trial);
assert(done.trial_seed==261210000+100*cid+trial,'Unexpected trial seed.');
snap=cp.Snapshots('read');cp.Snapshots('clear');
if strcmp(done.status.code,'planner_exception')||isfield(done.diagnostics,'status_before_budget')&&strcmp(done.diagnostics.status_before_budget.code,'planner_exception')
 error('Capture:Planner','%s',jsonencode(done.diagnostics));
end
actual=done.diagnostics.stages;
assert(actual.stage_limit_s==100);
if actual.first_s>100,assert(isempty(snap));end
if done.status.success && isempty(snap),error('Capture:Missing','Successful native result but no captured output.');end
settings=jsondecode(fileread(fullfile(root,'protocol','selected_settings.json')));
tag=sprintf('%s_%02d_%02d',name,cid,trial);
items=struct('planner',{},'case_id',{},'trial',{},'seed',{},'source_file',{},'record_key',{});
progress=zeros(numel(snap),2);
for i=1:numel(snap)
 a=snap{i};result=a.result;
 assert(result.case_id==cid&&strcmp(result.planner,name)&&result.status.success);
 if strcmp(result.kind,'path')&&isfield(settings,name)
  cfg=settings.(name);
  if isfield(cfg,'referenceMode'),result.path.reference_mode=cfg.referenceMode;end
  if isfield(cfg,'referenceSpeedCap'),result.path.reference_speed_cap_m_s=cfg.referenceSpeedCap;end
 end
 result.trial_seed=done.trial_seed;
 result.seed_search_s=done.seed_search_s;result.guidance_s=done.guidance_s;
 result.solver_stage_s=a.stage_s;result.computation_time_s=actual.first_s+a.stage_s;
 stage=actual;stage.solver_s=a.stage_s;stage.total_s=result.computation_time_s;
 result.diagnostics.stages=stage;
 result.diagnostics.budget_ms=100000;
 result.diagnostics.candidate=i;
 key=sprintf('%s_c%06d',tag,i);file=fullfile(folder,[key '.mat']);
 save(file,'result','-v7');
 items(i)=struct('planner',name,'case_id',cid,'trial',trial,'seed',done.trial_seed,'source_file',file,'record_key',key);
 progress(i,:)=[a.stage_s a.value];
end
if ~isempty(snap),assert(all(diff(progress(:,1))>=0)&&all(diff(progress(:,2))<0));end
row=struct('planner',name,'case_id',cid,'trial',trial,'seed',done.trial_seed, ...
 'expected_trials',rep,'stage',actual.kind,'preparation_s',actual.first_s,'return_stage_s',actual.solver_s, ...
 'return_wall_s',actual.total_s,'limit_s',100,'return_status',done.status.code, ...
 'candidates',numel(snap),'stage_s',progress(:,1),'native_value',progress(:,2));
writeFile(fullfile(folder,'capture.json'),row);
fprintf('%s actual %.4f + %.4f, %d snapshots, %s\n',tag,actual.first_s,actual.solver_s,numel(items),done.status.code);
if ~isempty(items),ExportTimedCandidates(items,fullfile(folder,'receipts'));end
writeFile(fullfile(folder,'ready.json'),row);
end

function writeFile(file,value)
fid=fopen([file '.tmp'],'w','n','UTF-8');assert(fid>=0);
cc=onCleanup(@()fclose(fid));fprintf(fid,'%s',jsonencode(value));clear cc
movefile([file '.tmp'],file);
end
