function ExportFreshReceipts(nativeDir,receiptDir)
% Export the completed pairs in one new RunRawPlanner campaign.
% Existing receipts are checkpoints only within this exact batch.
SetupCommonParking();cp.Budget('stop');
nativeDir=char(java.io.File(char(nativeDir)).getCanonicalPath());
receiptDir=char(java.io.File(char(receiptDir)).getCanonicalPath());
assert(isfolder(nativeDir)&&~strcmpi(nativeDir,receiptDir),'Expected separate raw and receipt folders.');
if ~isfolder(receiptDir),mkdir(receiptDir);end
root=fileparts(fileparts(mfilename('fullpath')));
registry=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
meta=dir(fullfile(nativeDir,'*.json'));
assert(~isempty(meta),'No native records.');
assert(numel(dir(fullfile(nativeDir,'*.mat')))==numel(meta),'Incomplete native MAT/JSON pairs.');
items=struct('planner',{},'case_id',{},'trial',{},'seed',{},'source_file',{});
campaign='';manifest='';
for k=1:numel(meta)
 file=fullfile(nativeDir,meta(k).name);m=jsondecode(fileread(file));
 idx=find(strcmp({registry.planner},m.planner));
 assert(isscalar(idx)&&ismember(m.case_id,1:12)&&ismember(m.trial,1:registry(idx).trials),'Unregistered trial in %s.',file);
 assert(m.seed==261210000+100*m.case_id+m.trial,'Wrong trial seed in %s.',file);
 assert(~isempty(m.configuration_id)&&~isempty(regexp(m.planner_source_sha256,'^[0-9A-Fa-f]{64}$','once'))&&~isempty(regexp(m.frozen_manifest_sha256,'^[0-9A-Fa-f]{64}$','once')), ...
  'An identified batch and a frozen SHA-256 manifest are required.');
 if k==1,campaign=m.configuration_id;manifest=m.frozen_manifest_sha256;end
 assert(strcmp(campaign,m.configuration_id)&&strcmp(manifest,m.frozen_manifest_sha256),'Mixed native campaigns.');
 key=sprintf('%s_%02d_%02d',m.planner,m.case_id,m.trial);
 src=fullfile(nativeDir,[key '.mat']);destination=fullfile(receiptDir,[key '.json']);
 assert(strcmp(meta(k).name,[key '.json'])&&isfile(src),'Invalid native pair %s.',key);
 if isfile(destination)
  old=jsondecode(fileread(destination));
  assert(strcmp(old.planner,m.planner)&&old.case_id==m.case_id&&old.trial==m.trial&&old.seed==m.seed&& ...
   strcmp(old.source_sha256,FreshFileHash(src))&&strcmp(old.metadata_sha256,FreshFileHash(file)), ...
   'Inconsistent receipt checkpoint %s. Select an empty output directory.',key);
  if ~isempty(old.reference_file)
   ref=fullfile(receiptDir,'references',[key '.mat']);
   assert(strcmp(old.reference_sha256,FreshFileHash(ref)),'Changed reference for %s.',key);
  end
  assert(~isfield(old,'reference_conversion_error')||~old.reference_conversion_error, ...
   'Unresolved reference conversion for %s. Inspect the receipt and export to a new directory.',key);
  continue
 end
 items(end+1)=struct('planner',m.planner,'case_id',m.case_id,'trial',m.trial,'seed',m.seed,'source_file',src); %#ok<AGROW>
end
if numel(meta)==12*sum([registry.trials])
 AuditEvaluationClocks(fullfile(receiptDir,'clock_preflight'));
end
if ~isempty(items),ExportSceneReferences(items,receiptDir);end
fprintf('Native pairs: %d. Exported: %d. Matching checkpoints: %d.\n',numel(meta),numel(items),numel(meta)-numel(items));
end
