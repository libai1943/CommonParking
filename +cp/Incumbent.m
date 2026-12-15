function value=Incumbent(action,candidate)
persistent best
switch action
 case 'clear',best=[];
 case 'set',best=candidate;
 case 'get'
 otherwise,error('CommonParking:Incumbent','Unknown action.');
end
value=best;
end
