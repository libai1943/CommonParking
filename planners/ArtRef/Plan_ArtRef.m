function result=Plan_ArtRef(c)
% Yang et al., IEEE T-ASE 2026, eq. 7. Windows MATLAB/Python interface.
cp.Budget('check');result=cp.EmptyResult('ArtRef',c.id,'trajectory');
o=triangle.Config();I=cp.InitialSearch(c,o.search);
if ~I.success,result.status.code='seed_failure';return;end
s=cp.OptimizationSeed(c,I,400);
w=getenv('COMMONPARKING_WORK');assert(~isempty(w));if ~isfolder(w),mkdir(w);end
folder=fullfile(w,sprintf('AR%02d',c.id));if ~isfolder(folder),mkdir(folder);end
src=fullfile(folder,'input.mat');dst=fullfile(folder,'output.mat');
assert(~isfile(dst),'Use a fresh scratch directory.');
pg=parking.PolygonData(c);polygons=pg.vertices;vehicle=c.vehicle;
save(src,'s','polygons','vehicle','-v7');
py=getenv('COMMONPARKING_ARTREF_PYTHON');if isempty(py),py='python';end
script=fullfile(fileparts(mfilename('fullpath')),'ArtRef.py');
[status,info]=system(sprintf('"%s" -B "%s" "%s" "%s"',py,script,src,dst));
if status~=0 || ~isfile(dst),error('ArtRef:python','%s',info);end
r=load(dst);result.diagnostics=struct('initial',s,'mpc',r);
result.solver=struct('success',logical(r.ok),'message',r.flag);
if ~r.ok,result.status.code='mpc_failure';result.status.message=r.flag;return;end
q=r.actual;h=r.h;
result.trajectory=struct('t',(0:399)'*h,'x',q(:,1),'y',q(:,2),'theta',q(:,3),'v',q(:,4),'phi',q(:,5),'a',[diff(q(:,4))/h;0],'omega',[diff(q(:,5))/h;0]);
result.status=struct('success',true,'code','solved','message','All rolling NLP windows solved.');
end
