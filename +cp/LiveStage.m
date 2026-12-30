function out=LiveStage(action,kind,proof)
% One timer per attempted call. A stage transition can occur only once.
persistent stamp split evidence name
switch action
 case 'start'
  stamp=tic;split=0;evidence=struct();name='single';
  cp.Budget('start',100);
 case 'begin'
  assert(strcmp(name,'single'),'Duplicate planning stage.');
  name=kind;
 case 'finish'
  assert(strcmp(kind,name)&&split==0,'Invalid stage boundary.');
  split=toc(stamp); evidence=proof;
  if split>100,error('CommonParking:BudgetExceeded','First stage exceeded 100 seconds.');end
  cp.Budget('start',100);
 case 'info'
  elapsed=toc(stamp);
  if ~strcmp(name,'single') && split==0,split=elapsed;end
  out=struct('kind',name,'first_s',split,'solver_s',max(0,elapsed-split), ...
   'total_s',elapsed,'stage_limit_s',100,'evidence',evidence);
  return
 otherwise,error('Unknown stage operation.');
end
out=[];
end
