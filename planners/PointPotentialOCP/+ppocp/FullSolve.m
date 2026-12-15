function [z,info]=FullSolve(c,N,points,z,o)
% Same full signed point potential, fixed endpoints and Hermite-Simpson
% equations as ppocp.Solve. Use IPOPT's sparse interior-point backend.
cp.Budget('check');clock=tic;assert(N==400 && o.collisionMargin==0);
v=c.vehicle;t=c.task;folder=cp.RuntimeDirectory();
root=fileparts(fileparts(mfilename('fullpath')));
binary=getenv('COMMONPARKING_POINT_DIR');if isempty(binary),binary=fullfile(tempdir,'CommonParking','point-potential',computer('arch'));end
runtime.ampl=fullfile(binary,'full_ipopt.exe');assert(isfile(runtime.ampl),'Build PointPotentialOCP with build_full.ps1 first.');
if isfile(fullfile(binary,['point_full_mex.' mexext])),addpath(binary);end
lib=getenv('COMMONPARKING_IPOPT_LIBDIR');assert(~isempty(lib),'Set COMMONPARKING_IPOPT_LIBDIR to the runtime folder containing libipopt-3.dll.');
assert(isfile(fullfile(lib,'libipopt-3.dll')));path0=getenv('PATH');setenv('PATH',[lib,pathsep,path0]);restore=onCleanup(@()setenv('PATH',path0));
fid=fopen(fullfile(folder,'input.txt'),'w');clean=onCleanup(@()fclose(fid));
fprintf(fid,'%d %d ',size(points,1),o.maxIterations);
fprintf(fid,'%.17g ',[min(o.maxSeconds,max(.1,cp.Budget('remaining')-7)),v.lw,v.amax,v.wmax,v.vmax,v.phimax,v.lw+v.lf,v.lr,v.lb/2,t.xf,t.yf,t.thetaf]);fprintf(fid,'\n');
fprintf(fid,'%.17g %.17g\n',points');fprintf(fid,'%.17g\n',z);clear clean
[proc,log]=cp.RunAmpl(runtime,folder,'input.txt',cp.Budget('remaining'));
fid=fopen(fullfile(folder,'ipopt.log'),'w');fprintf(fid,'%s',log);fclose(fid);
info=struct('success',false,'flag',-1,'ipopt_native_return',NaN,'process_code',proc,'log_file',fullfile(folder,'ipopt.log'),'seconds',toc(clock),'cost',NaN,'infeasibility',Inf,'nodes',N,'backend','IPOPT/full-signed-max');
if proc~=0||~isfile(fullfile(folder,'answer.txt')),fprintf('IPOPT process %d: %s\n',proc,folder);return;end
fid=fopen(fullfile(folder,'answer.txt'),'r');a=fscanf(fid,'%f');fclose(fid);if numel(a)~=numel(z)+2||any(~isfinite(a)),return;end
status=a(1);info.ipopt_native_return=status;info.full_grid_evaluations=a(2);z=a(3:end);q=reshape(z(1:end-1),5,N);
ctx=struct('grid',linspace(0,1,N),'points',points,'vehicle',v,'constraintForm','signed_max');
[ineq,eq]=ppocp.Constraints(z,ctx);
violation=max([0;ineq;abs(eq);abs(q(:,1));abs(q(:,end)-[t.xf;t.yf;t.thetaf;0;0]);abs(q(4,:))'-v.vmax;abs(q(5,:))'-v.phimax;.05-z(end);z(end)-600]);
info.success=ismember(status,[0,1])&&violation<=o.constraintTolerance;
info.flag=double(info.success);info.infeasibility=violation;info.cost=z(end);
fprintf('case %d IPOPT native %d, %.6f s, violation %.3g, %d full grids, %.2f sec\n',c.id,status,z(end),violation,a(2),toc(clock));
end
