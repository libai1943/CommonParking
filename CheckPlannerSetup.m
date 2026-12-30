function report=CheckPlannerSetup()
% Check the registry, data and build products without running a parking task.
root=SetupCommonParking();
records=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
settings=jsondecode(fileread(fullfile(root,'protocol','selected_settings.json')));
ids=string({records.planner})';
dirs=dir(fullfile(root,'planners'));dirs=dirs([dirs.isdir]&~startsWith({dirs.name},'.'));
assert(~isempty(ids)&&numel(unique(ids))==numel(ids)&&isequal(sort(ids),sort(string({dirs.name})')) ...
 &&isequal(sort(ids),sort(string(fieldnames(settings)))),'Planner folders and registry must agree.');
assert(all(ismember([records.trials],[1,30])),'Unexpected trial count.');
for k=1:numel(ids)
 fn=['Run_' char(ids(k))];
 assert(strcmpi(which(fn),fullfile(root,'planners',char(ids(k)),[fn '.m'])),'Missing or shadowed entry point %s.',fn);
end
for k=1:12
 c=LoadCase(k);p=cp.PlanningCase(c);
 assert(c.id==k&&p.planning_body_buffer_m==0.01&&isequaln(c.vehicle,p.physical_vehicle));
 assert(abs(p.vehicle.lb-c.vehicle.lb-.02)<1e-10&&abs(p.vehicle.length-c.vehicle.length-.02)<1e-10);
end
fprintf('%d planners, 12 physical cases, %d registered calls.\n',numel(ids),12*sum([records.trials]));
labels={};ready=[];
row('PrAC lattice',isfile(fullfile(root,'planners','PrAC','PrAC_library.mat')));
for f={'quadprog','linprog','reedsSheppConnection','KDTreeSearcher','knnsearch','bwdist','bwdistgeodesic','sinc', ...
        'parpool','parcluster','gcp','parfeval'}
 row(['MATLAB ' f{1}],~isempty(which(f{1})));
end
if ~isempty(which('parcluster'))
 try
  cluster=parcluster('Processes');
  row('Local process workers',cluster.NumWorkers>=1);
 catch err
  fprintf('Local process pool unavailable: %s\n',err.message);
  row('Local process workers',false);
 end
end
native=getenv('COMMONPARKING_NATIVE_DIR');
if isempty(native),native=fullfile(tempdir,'CommonParking','native',computer('arch'));end
for ext={'hc_steer_mex','hcr_steer_mex','cc_steer_mex','guostrategy_mex','gha_mex','directmap_mex','wadappr_mex', ...
          'bl_dijkstra_mex','bicchi_tangents_mex','hjba_hj_mex'}
 name=ext{1};
 row(name,exist(name,'file')==3&&strcmpi(which(name),fullfile(native,[name '.' mexext])));
end
library=getenv('COMMONPARKING_NMPC_LIB');
if isempty(library),library=fullfile(root,'scoring','segment_nmpc.dll');end
row('NMPC controller',isfile(library));
python=getenv('COMMONPARKING_PYTHON');
assert(isfile(python),'Set COMMONPARKING_PYTHON to the full executable path.');
[code,solverReport]=system(sprintf('"%s" -B "%s"',python,fullfile(root,'common','casadi','check_ma57.py')));
disp(solverReport);row('CasADi / IPOPT / MA57',code==0);
report=table(string(labels(:)),logical(ready(:)),'VariableNames',{'Component','Found'});
disp(report);
if ~all(ready),fprintf('See SETUP.md for missing or shadowed dependencies.\n');end
 function row(label,ok)
  labels{end+1}=label;ready(end+1)=ok;
 end
end
