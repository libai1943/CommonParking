function RunCampaign(work,order)
% Run registered trials serially. A first pass exercises all adapters on case 3.
% Complete cases are checkpoints, never planner or scoring inputs.
root=SetupCommonParking();addpath(fullfile(root,'scoring'));python=getenv('COMMONPARKING_PYTHON');
assert(isfile(python),'Set COMMONPARKING_PYTHON first.');
assert(isempty(getenv('COMMONPARKING_TUNING')),'External overrides cannot be used in a registered campaign.');
work=char(java.io.File(char(work)).getCanonicalPath());
if ~isfolder(work),mkdir(work);end
lock=java.io.File(fullfile(work,'running.lock'));
assert(lock.createNewFile(),'This batch already has a worker. Check its process before resuming.');
unlock=onCleanup(@()lock.delete()); %#ok<NASGU>
reg=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
names=string({reg.planner});
if nargin<2,order=names;end
order=reshape(string(order),1,[]);assert(isequal(sort(order),sort(names)),'Expected the complete registry.');
out=fullfile(work,'native');if ~isfolder(out),mkdir(out);end
original={getenv('COMMONPARKING_PLANNER_SHA256'),getenv('COMMONPARKING_MANIFEST_SHA256'),getenv('COMMONPARKING_CONFIGURATION_ID')};
restore=onCleanup(@()restoreEnv(original));
srcPath=fullfile(root,'protocol','source_manifest.py');
src=sources(python,srcPath);
setenv('COMMONPARKING_MANIFEST_SHA256',src.manifest);
setenv('COMMONPARKING_CONFIGURATION_ID','live-stage-v1');
fprintf('MANIFEST %s %s\n',src.manifest,datestr(now,31));
for pass=1:2
 for item=order
  if isfile(fullfile(work,'pause')),disp('Paused between calls');return;end
  name=char(item);idx=find(names==item);done=fullfile(work,[name '.done']);issue=fullfile(work,[name '.error']);
  if isfile(issue),continue;end
  % Validate all existing files in pass two, even with a completion marker.
  if pass==1&&isfile(done),continue;end
  try
   actual=sources(python,srcPath);
   assert(strcmp(src.shared,actual.shared)&&strcmp(src.manifest,actual.manifest)&&strcmp(src.planners.(name),actual.planners.(name)),...
       'Source changed during execution. Isolate the affected results.');
   setenv('COMMONPARKING_PLANNER_SHA256',src.planners.(name));
   sourceFile=fullfile(work,[name '.sources.json']);
   if ~isfile(sourceFile)
    writeFile(sourceFile,jsonencode(src));
   else
    old=jsondecode(fileread(sourceFile));
    assert(strcmp(old.shared,src.shared)&&strcmp(old.manifest,src.manifest)&&strcmp(old.planners.(name),src.planners.(name)),'Checkpoint mismatch.');
   end
   cases=1:12;trials=1:reg(idx).trials;
   if pass==1,cases=3;trials=1;end
   for k=cases
    for trial=trials
     if isfile(fullfile(work,'pause')),disp('Paused between calls');return;end
     tag=sprintf('%s_%02d_%02d',name,k,trial);stem=fullfile(out,tag);
     if isfile([stem '.json'])
      prev=jsondecode(fileread([stem '.json']));
      assert(isfile([stem '.mat'])&&strcmp(prev.frozen_manifest_sha256,src.manifest)&&strcmp(prev.planner_source_sha256,src.planners.(name))&& ...
        strcmp(prev.planner,name)&&prev.case_id==k&&prev.trial==trial&&prev.seed==261210000+100*k+trial,'Incompatible checkpoint.');
      assert(isfield(prev,'serialized_mat_sha256')&&strcmp(prev.serialized_mat_sha256,FreshFileHash([stem '.mat'])), ...
        'Native output changed. Start a new campaign directory.');
      assert(~strcmp(prev.planner_status.code,'planner_exception'),'Exception in checkpoint');continue
     end
     assert(~isfile(done),'A completed planner is missing a trial. Use a new campaign directory.');
     fprintf('START %s %s\n',tag,datestr(now,31));
     [m,row]=RunRawPlanner(name,k,trial,out);
     fprintf('END %s native=%d code=%s search=%.6f guidance=%.6f solver=%.6f total=%.6f\n',tag,m.status.success,m.status.code,row.seed_search_s,row.guidance_s,row.solver_stage_s,row.planning_wall_s);
     if strcmp(m.status.code,'planner_exception'),error('Runner:Exception','%s',m.diagnostics.exception);end
    end
   end
   if pass==2&&~isfile(done),writeFile(done,datestr(now,31));end
  catch err
   txt=getReport(err,'extended','hyperlinks','off');disp(txt);writeFile(issue,txt);
  end
 end
 fprintf('PASS %d FINISHED\n',pass);
end
assert(isempty(dir(fullfile(work,'*.error'))),'Execution errors recorded. Diagnose them before scoring.');
assert(numel(dir(fullfile(out,'*.json')))==12*sum([reg.trials]),'Incomplete experiment.');
end
function src=sources(python,path)
[status,json]=system(sprintf('"%s" -B "%s"',python,path));assert(status==0,json);src=jsondecode(json);
end
function restoreEnv(original)
setenv('COMMONPARKING_PLANNER_SHA256',original{1});setenv('COMMONPARKING_MANIFEST_SHA256',original{2});setenv('COMMONPARKING_CONFIGURATION_ID',original{3});
end
function writeFile(file,txt)
f=fopen([file '.tmp'],'w','n','UTF-8');assert(f>=0);closeFile=onCleanup(@()fclose(f));fprintf(f,'%s',txt);clear closeFile
movefile([file '.tmp'],file);
end
