function value=Budget(action,seconds)
% Independent stage clock. A first solution records a timestamp only.
persistent timer limit active first extended
if isempty(active),active=false;end
switch action
 case 'active',value=active;
 case 'full',value=active && isequal(extended,true);
 case 'start'
  extended=cp.Snapshots('active');
  timer=tic;limit=seconds;active=true;first=NaN;value=limit;
 case 'stop',active=false;value=Inf;
 case 'elapsed',if active,value=toc(timer);else,value=0;end
 case 'first'
  if active&&isnan(first),first=toc(timer);end
  value=first;
 case 'info'
  if active,elapsed=toc(timer);else,elapsed=0;end
  value=struct('first_solution_s',first,'current_deadline_s',limit,'elapsed_s',elapsed);
 case 'remaining'
  if active,value=max(0,limit-toc(timer));else,value=Inf;end
 case 'reserve'
  if active&&extended,value=0;elseif active,value=min(1,max(.005,.1*limit));else,value=.3;end
 case 'expired',value=active&&toc(timer)>=limit-(~extended)*min(.15,.05*limit);
 case 'check'
  if active&&toc(timer)>=limit-(~extended)*min(3,.05*limit),error('CommonParking:BudgetExceeded','The planning deadline was reached.');end
  value=[];
 otherwise,error('CommonParking:BudgetAction','Unknown deadline action.');
end
end
