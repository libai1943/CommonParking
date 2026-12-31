function TestCaptureBudgets()
% Exercise actual planner entry points without modifying any stored experiment.
SetupCommonParking();cp.Incumbent('clear');cp.Snapshots('clear');cp.Budget('stop');
cleanup=onCleanup(@resetState); %#ok<NASGU>
% A branch that spent its entire stage in the worker queue gets no expansions.
c=cp.PlanningCase(LoadCase(7));o=hjba.Config();
q=[c.task.x0 c.task.y0 c.task.theta0];
bounds=[q(1:2)-100;q(1:2)+100];
o.stageEndMs=double(java.lang.System.currentTimeMillis())-1000;
expired=hjba.Branch(c,q,bounds,o);
assert(~expired.success&&all(expired.expanded==0));
% A complete connection should outlive the exploratory step's time slice.
cp.Snapshots('begin','OSEHS');
c=cp.PlanningCase(LoadCase(4));o=osehs.Config();
[route,report]=osehs.Explore(c,o);assert(report.success);
cp.Budget('start',100);
seen=false;
[~,info]=osehs.Search(route,c,o,o.stepFactors(1),5,@record);
assert(seen&&info.success&&info.time_s>5);
fprintf('OSEHS elapsed %.3f, expanded %d, generated %d.\n',info.time_s,info.expanded,info.generated);
assert(cp.Budget('remaining')<=95);
disp('Capture deadlines passed.');
 function record(~,~)
  seen=true;
 end
end

function resetState()
cp.Budget('stop');cp.Incumbent('clear');cp.Snapshots('clear');
end
