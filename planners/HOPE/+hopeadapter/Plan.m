function result=Plan(c,trial)
% Use the published SAC policy, then convert its native primitives to MATLAB.
here=fileparts(fileparts(mfilename('fullpath')));root=fileparts(fileparts(here));
python=getenv('COMMONPARKING_PYTHON');if isempty(python),python='python';end
source=getenv('COMMONPARKING_HOPE_SOURCE');
assert(isfolder(source)&&isfile(fullfile(source,'configs.py')),'Set COMMONPARKING_HOPE_SOURCE to the HOPE src directory.');
folder=cp.RuntimeDirectory();
cfg=jsondecode(fileread(fullfile(root,'protocol','selected_settings.json')));o=cfg.HOPE;
args={python,fullfile(here,'RunPolicy.py'),'--source',source,'--cases',fullfile(root,'cases'),'--output',folder, ...
 '--case-id',num2str(c.id),'--trial-id',num2str(trial),'--budget-s','100','--padding',num2str(o.padding_m), ...
 '--max-steps',num2str(o.max_steps),'--checkpoint',o.checkpoint};
assert(~any(cellfun(@(x)contains(x,'"')||contains(x,newline),args)),'Invalid path.');
cmd=strjoin(cellfun(@(x)['"' x '"'],args,'UniformOutput',false),' ');
[status,log]=system(cmd);
assert(status==0,'HOPE inference error: %s',log);
n=jsondecode(fileread(fullfile(folder,sprintf('HOPE_%02d_%02d.json',c.id,trial))));
assert(n.case_id==c.id&&n.trial==trial&&n.seed==261210000+100*c.id+trial);
result=hopeadapter.FromNative(n,c,o);
end
