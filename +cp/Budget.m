function value=Budget(action,seconds)
% One wall deadline for the entire online planning call, across all stages.
persistent timer limit active
if isempty(active),active=false;end
switch action
 case 'start'
  timer=tic;limit=seconds;active=true;value=limit;
 case 'stop'
  active=false;value=Inf;
 case 'remaining'
  if active,value=max(0,limit-toc(timer));else,value=Inf;end
 case 'expired'
  value=active&&toc(timer)>=limit;
 case 'check'
  if active&&toc(timer)>=limit,error('CommonParking:BudgetExceeded','The 5000 ms planning deadline was reached.');end
  value=[];
 otherwise,error('CommonParking:BudgetAction','Unknown deadline action.');
end
end
