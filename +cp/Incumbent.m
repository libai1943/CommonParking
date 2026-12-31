function value=Incumbent(action,candidate,varargin)
persistent best
switch action
 case 'clear',best=[];
 case 'set'
  if cp.Snapshots('active')
   if nargin==3,t=varargin{1};else,t=cp.Budget('elapsed');end
   if t>100,error('CommonParking:BudgetExceeded','Candidate after stage deadline.');end
   cp.Snapshots('offer',candidate,t);
  end
  best=candidate;
 case 'get'
 otherwise,error('CommonParking:Incumbent','Unknown action.');
end
value=best;
end
