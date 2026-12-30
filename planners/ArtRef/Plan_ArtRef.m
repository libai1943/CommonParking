function result=Plan_ArtRef(c)
% Yang et al., IEEE T-ASE 2026, eq. 7. Windows MATLAB/Python interface.
cp.Budget('check');result=cp.EmptyResult('ArtRef',c.id,'trajectory');
I=cp.InitialSearch(c,[]);result.diagnostics.search=I;
if ~I.success,result.status.code='seed_failure';return;end
s=cp.OptimizationSeed(c,I,400);
folder=cp.RuntimeDirectory();
src=fullfile(folder,'input.mat');dst=fullfile(folder,'output.mat');
assert(~isfile(dst),'Use a fresh scratch directory.');
pg=parking.PolygonData(c);polygons=pg.vertices;vehicle=c.vehicle;
max_seconds=max(.1,cp.Budget('remaining')-3);
save(src,'s','polygons','vehicle','max_seconds','-v7');
runtime.executable=getenv('COMMONPARKING_PYTHON');if isempty(runtime.executable),runtime.executable='python';end
script=fullfile(fileparts(mfilename('fullpath')),'ArtRef.py');
[status,info]=cp.RunProcess(runtime,folder,script,cp.Budget('remaining'));
if status==124,error('CommonParking:BudgetExceeded','ArtRef exceeded the solver time budget.');end
if status~=0 || ~isfile(dst),error('ArtRef:python','%s',info);end
r=load(dst);result.diagnostics.initial=s;result.diagnostics.mpc=r;
assert(strcmp(r.linear_solver,'ma57'));
result.solver=struct('success',logical(r.ok),'message',r.flag,'backend','CasADi/IPOPT','linear_solver',r.linear_solver);
if ~r.ok,result.status.code='mpc_failure';result.status.message=r.flag;return;end
q=r.actual;h=r.h;
result.trajectory=struct('t',(0:399)'*h,'x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,4),'phi',q(:,5),'a',[diff(q(:,4))/h;0],'omega',[diff(q(:,5))/h;0]);
result.status=struct('success',true,'code','solved','message','All rolling NLP windows solved.');
end
