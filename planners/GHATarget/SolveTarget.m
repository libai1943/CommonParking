function [trajectory,solver] = SolveTarget(c,initial,boxes,discs,options)
cp.Budget('check');
folder=cp.RuntimeDirectory();
N=numel(initial.t);v=c.vehicle;
t=c.task;boundary=[t.x0 t.y0 t.theta0 t.xf t.yf initial.theta(end)];
d=struct('N',N,'D',discs.count,'lw',v.lw,'vmax',v.vmax,'amax',v.amax,...
    'phimax',v.phimax,'wmax',v.wmax,'max_time',options.maxTime);
d.boundary=cp.NlpArray(boundary);
d.offset=cp.NlpArray(discs.offsets,[1 1]);
d.box=cp.NlpArray(boxes,[1 1 1]);
u=struct('tf',min(initial.t(end),options.maxTime));
for key={'x','y','theta','v','phi','a'}
    name=key{1};u.(name)=cp.NlpArray(initial.(name));
end
u.w=cp.NlpArray(initial.omega);
out=struct('candidate','@t x y theta v phi a w');
d.beta=options.beta;d.gamma=options.gamma;d.comfort=options.weights(2);
d.trust=cp.NlpArray([initial.x initial.y],[1 1]);
directions=ones(N,1);directions(initial.v<0)=-1;
d.drive=cp.NlpArray(directions);
opt=struct('tol',1e-7,'acceptable_tol',1e-7,'max_iter',options.maxIterations,...
    'max_cpu_time',options.maxCpuSeconds,'print_level',3);
old=pwd;restore=onCleanup(@()cd(old));cd(folder);
[process,log]=cp.RunNlp('GHATarget','model',folder,d,u,opt,out,max(.1,cp.Budget('remaining')-1.5));
f=fopen('solver.log','w');fprintf(f,'%s',log);fclose(f);
solver=struct('success',false,'process_exit_code',process,'solve_result_num',NaN,'message','','working_directory',folder);
trajectory=[];
if isfile('status.txt')
    lines=splitlines(string(fileread('status.txt')));solver.solve_result_num=str2double(lines(1));solver.message=char(join(lines(2:end),newline));
    solver.success=process==0&&solver.solve_result_num>=0&&solver.solve_result_num<100&&strcmp(lines(2),'solved');
else,solver.message=log;end
if isfile('candidate.txt')
    z=readmatrix('candidate.txt','FileType','text');
    if isequal(size(z),[N 8])&&isreal(z)&&all(isfinite(z),'all')&&all(diff(z(:,1))>0)
        trajectory=struct('t',z(:,1),'x',z(:,2),'y',z(:,3),'theta',z(:,4),'v',z(:,5),'phi',z(:,6),'a',z(:,7),'omega',z(:,8));
    else,solver.success=false;solver.message='Invalid candidate output.';end
else
    solver.success=false;solver.message='Solver did not write a candidate output.';
end
end

