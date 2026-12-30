function [exitCode,log] = RunNlp(planner,model,folder,data,initial,options,outputs,maxWallSeconds,stage)
% Each call creates a new CasADi problem. Staged solves can only use an
% explicitly named warm start from this planner's private job directory.
cp.Budget('check');
if nargin<9,stage=struct();end
root=fileparts(fileparts(mfilename('fullpath')));
worker=fullfile(root,'common','casadi','worker.py');
runtime=struct('executable',getenv('COMMONPARKING_PYTHON'));
assert(~isempty(runtime.executable)&&isfile(runtime.executable), ...
    'Set COMMONPARKING_PYTHON to the absolute path of a Python interpreter with CasADi.');
assert(isfolder(folder)&&isfile(worker));
job=struct('planner',planner,'model',model,'data',data,'initial',initial,...
    'options',options,'outputs',outputs,'stage',stage);
job.wall=min([maxWallSeconds,100,cp.Budget('remaining')]);
assert(isscalar(job.wall)&&job.wall>0&&isfinite(job.wall));
% Never consume files left by a previous inner iteration.
names=[fieldnames(outputs);{'status';'dual_status';'status1';'status2';'status3';'status4'}];
for k=1:numel(names)
    path=fullfile(folder,[names{k} '.txt']);
    if isfile(path),delete(path);end
end
path=fullfile(folder,'job.json');
f=fopen(path,'w','n','UTF-8');assert(f>=0);cleanup=onCleanup(@()fclose(f));
fprintf(f,'%s',jsonencode(job,'ConvertInfAndNaN',false));clear cleanup;
[exitCode,log]=cp.RunProcess(runtime,folder,{'-B',worker,path},min(job.wall,cp.Budget('remaining')));
end
