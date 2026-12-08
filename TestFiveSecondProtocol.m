function TestFiveSecondProtocol()
SetupCommonParking();cp.Budget('stop');
o=struct('maxSeconds',60,'maxTime',600,'clearance',.12,'kappa_max',.3, ...
 'search',struct('maxSeconds',180,'clearance',.12));
cp.Budget('start',.1);q=cp.ApplyBudget(o);
assert(q.maxSeconds<=.1&&q.search.maxSeconds<=.1);
assert(q.maxTime==600&&q.kappa_max==.3&&q.clearance==.01&&q.search.clearance==.01);
pause(.12);assert(cp.Budget('expired'));caught=false;
try,cp.Budget('check');catch e,caught=strcmp(e.identifier,'CommonParking:BudgetExceeded');end
assert(caught);cp.Budget('stop');assert(isinf(cp.Budget('remaining')));
setenv('COMMONPARKING_REPEAT_SEED','261209101');assert(cp.TrialSeed(7)==261209101);
setenv('COMMONPARKING_REPEAT_SEED','261209102');assert(cp.TrialSeed(7)==261209102);
setenv('COMMONPARKING_REPEAT_SEED','');assert(cp.TrialSeed(7)==7);
fprintf('Shared deadline, physical-bound preservation, safety margin and varying seeds passed.\n');
end
