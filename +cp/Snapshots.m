function out=Snapshots(action,r,t)
% Per-call native improvements only. No controller, file I/O or scoring on the clock.
persistent active log threshold name
out=[];
switch action
 case 'active'
  out=isequal(active,true);
 case 'begin'
  assert(~isequal(active,true));active=true;name=char(r);threshold=Inf;log={};
 case 'clear'
  active=false;log={};threshold=Inf;name='';
 case 'read'
  out=log;
 case 'offer'
  assert(isequal(active,true)&&strcmp(r.planner,name)&&r.status.success&&~isempty(r.(r.kind)), ...
    'CommonParking:Capture','Expected a complete native output.');
  assert(isfield(r.solver,'native_cost'),'CommonParking:Capture','Missing native cost.');
  v=r.solver.native_cost;
  assert(isscalar(v)&&isfinite(v)&&isreal(v)&&isscalar(t)&&isfinite(t)&&t>=0&&t<=100);
  if v>=threshold,return;end
  assert(isempty(log)||t>=log{end}.stage_s);
  % Keep the output vector and solver status, never a copy of the evolving tree.
  diag=struct();
  for key={'selected_candidate_solver','native','mesh'}
   if isfield(r.diagnostics,key{1}),diag.(key{1})=r.diagnostics.(key{1});end
  end
  r.diagnostics=diag;
  log{end+1}=struct('stage_s',t,'value',v,'result',r);threshold=v;
 otherwise,error('CommonParking:Capture','Unknown action.');
end
end
