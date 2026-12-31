function TestStageClock()
% No sleeps. Check the stage deadline and acceptance of in-budget updates.
SetupCommonParking();resetState();cleanup=onCleanup(@resetState); %#ok<NASGU>
for capture=[false true]
 if capture,cp.Snapshots('begin','Demo');end
 cp.Budget('start',100);
 assert(cp.Budget('full')==capture);
 t=cp.Budget('first');
 assert(cp.Budget('first')==t);
 info=cp.Budget('info');assert(info.current_deadline_s==100&&info.first_solution_s==t);
 if capture
  r=cp.EmptyResult('Demo',1,'path');r.status.success=true;r.path=struct('x',[0 1]);
  r.solver.native_cost=9;cp.Incumbent('set',r,.1);
  r.solver.native_cost=9;cp.Incumbent('set',r,1);
  r.solver.native_cost=12;cp.Incumbent('set',r,15);
  r.solver.native_cost=7;cp.Incumbent('set',r,100);
  rejected=false;
  try
   r.solver.native_cost=3;cp.Incumbent('set',r,100.001);
  catch ex
   if ~strcmp(ex.identifier,'CommonParking:BudgetExceeded'),rethrow(ex);end
   rejected=true;
  end
  v=cp.Snapshots('read');assert(rejected&&numel(v)==2);
  assert(v{1}.value==9&&v{1}.stage_s==.1&&v{2}.value==7&&v{2}.stage_s==100);
 end
 cp.Budget('stop');cp.Budget('start',100);
 info=cp.Budget('info');assert(isnan(info.first_solution_s)&&info.current_deadline_s==100);
 resetState();
end
disp('Independent stage clock and strict candidate capture passed.');
end
function resetState()
cp.Budget('stop');cp.Incumbent('clear');cp.Snapshots('clear');
end
