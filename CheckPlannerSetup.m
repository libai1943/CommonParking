function report=CheckPlannerSetup()
% Inspect the registry, data and external dependencies without solving a case.
root=SetupCommonParking();
records=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
settings=jsondecode(fileread(fullfile(root,'protocol','selected_settings.json')));
ids=string({records.planner})';
dirs=dir(fullfile(root,'planners'));dirs=dirs([dirs.isdir]&~startsWith({dirs.name},'.'));
assert(numel(ids)==73&&numel(unique(ids))==73&&isequal(sort(ids),sort(string({dirs.name})')) ...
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
fprintf('%d planner entries and 12 physical cases verified.\n',numel(ids));
labels={};ready=[];
for f={'fmincon','fminunc','quadprog','reedsSheppConnection','parpool'}
 row(['MATLAB ' f{1}],~isempty(which(f{1})));
end
native={
 'BIAGT','biagt','biagt_rs_mex'
 'BICCHI_TANGENTS','bicchi-tangents','bicchi_tangents_mex'
 'BL_DIJKSTRA','bl-dijkstra','bl_dijkstra_mex'
 'CC','cc-steer','cc_steer_mex'
 'DPGRID','dpgrid','dpgrid_mex'
 'GRAPH_BELLMAN','graph-bellman','graph_bellman_mex'
 'HC','hc-steer','hc_steer_mex'
 'HCR','hcr-steer','hcr_steer_mex'
 'HJBA','hjba','hjba_hj_mex'};
for k=1:size(native,1)
 base=envOr(['COMMONPARKING_' native{k,1} '_DIR'],fullfile(tempdir,'CommonParking',native{k,2},computer('arch')));
 row(native{k,3},isfile(fullfile(base,[native{k,3} '.' mexext])));
end
for ext={'guostrategy_mex','gha_mex','directmap_mex','wadappr_mex','sobolrs_mex'}
 row(ext{1},exist(ext{1},'file')==3);
end
row('PrAC lattice',isfile(fullfile(root,'planners','PrAC','PrAC_library.mat')));
art=envOr('COMMONPARKING_ARTREF_PYTHON','python');
row('ArtRef Python with CasADi and SciPy',system(['"' art '" -c "import casadi, scipy, numpy"'])==0);
try
 cp.AmplRuntime();ampl=true;
catch
 ampl=false;
end
row('AMPL and IPOPT binaries',ampl);
point=envOr('COMMONPARKING_POINT_DIR',fullfile(tempdir,'CommonParking','point-potential',computer('arch')));
row('PointPotentialOCP CLI and MEX',isfile(fullfile(point,'full_ipopt.exe'))&&isfile(fullfile(point,['point_full_mex.' mexext])));
row('PointPotentialOCP runtime',isfile(fullfile(getenv('COMMONPARKING_IPOPT_LIBDIR'),'libipopt-3.dll')));
hope=getenv('COMMONPARKING_HOPE_SOURCE');
python=envOr('COMMONPARKING_PYTHON','python');
row('HOPE Python interpreter',system(['"' python '" --version'])==0);
row('HOPE source and SAC1 checkpoint',isfile(fullfile(hope,'configs.py'))&&isfile(fullfile(hope,'model','ckpt','HOPE_SAC1.pt')));
seed=envOr('COMMONPARKING_SHARED_SEEDS',fullfile(root,'data','shared_seeds_1cm'));
row('Hybrid A* search seeds',hasCases(fullfile(seed,'f080')));
row('HJBA guidance',hasCases(envOr('COMMONPARKING_HJBA_GUIDANCE',fullfile(root,'data','hjba_guidance_1cm'))));
report=table(string(labels(:)),logical(ready(:)),'VariableNames',{'Component','Found'});
disp(report);
if ~all(ready),fprintf('See SETUP.md for dependencies used by individual methods.\n');end
 function row(label,ok)
  labels{end+1}=label;ready(end+1)=ok;
 end
end
function value=envOr(name,default)
value=getenv(name);if isempty(value),value=default;end
end
function ok=hasCases(folder)
ok=all(arrayfun(@(k)isfile(fullfile(folder,sprintf('Case%d.mat',k))),1:12));
end

