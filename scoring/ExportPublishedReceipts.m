function ExportPublishedReceipts(folder,planner)
% Public replay only. Never accept a partially specified or unregistered batch.
if nargin<2,planner='';end
planner=char(planner);
assert(isempty(planner)||~isempty(regexp(planner,'^[a-zA-Z][a-zA-Z0-9_]*$','once')),'Invalid planner.');
root=SetupCommonParking();cp.Budget('stop');
folder=char(java.io.File(char(folder)).getCanonicalPath());
out=fullfile(folder,'receipts');
assert(~isfolder(out),'Public replay needs a fresh receipt directory.');
python=getenv('COMMONPARKING_PYTHON');if isempty(python),python='python';end
manifest=[tempname(folder) '.json'];
cleanup=onCleanup(@()removeList(manifest)); %#ok<NASGU>
% Pass paths as process arguments. No shell expansion for spaces or special characters.
args={python,'-B',fullfile(root,'results','replay_inputs.py'),folder,manifest};
if ~isempty(planner),args=[args {'--planner',planner}];end
cmd=java.util.ArrayList();for k=1:numel(args),cmd.add(java.lang.String(args{k}));end
builder=java.lang.ProcessBuilder(cmd);builder.redirectErrorStream(true);
proc=builder.start();lines=java.io.BufferedReader(java.io.InputStreamReader(proc.getInputStream()));
while true
 s=lines.readLine();if isempty(s)&&~isjava(s),break;end
 disp(char(s));
end
assert(proc.waitFor()==0 && isfile(manifest),'Published input checks failed.');
items=jsondecode(fileread(manifest));
assert(~isempty(items),'No verified records.');
if isempty(planner),AuditEvaluationClocks(fullfile(out,'clock_preflight'));end
ExportSceneReferences(items,out);
for k=1:numel(items)
 a=items(k);key=sprintf('%s_%02d_%02d',a.planner,a.case_id,a.trial);
 receipt=jsondecode(fileread(fullfile(out,[key '.json'])));
 assert(strcmp(receipt.source_sha256,a.mat_hash)&&strcmp(receipt.metadata_sha256,a.meta_hash)&& ...
  (~isfield(receipt,'reference_conversion_error')||~receipt.reference_conversion_error), ...
  'Unverified public receipt %s.',key);
end
fprintf('Exported %d verified public receipts.\n',numel(items));
end

function removeList(file)
if isfile(file),delete(file);end
end
