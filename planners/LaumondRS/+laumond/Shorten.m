function [primitives,info]=Shorten(start,primitives,c,options,connection)
b=cp.Budget('info');
reserve=min(1,.1*b.current_deadline_s);
clock=tic;initialLength=sum(abs(primitives(:,1)));length=initialLength;failures=0;accepted=0;attempts=0;
cache=arcCache(start,primitives);
try
for iteration=1:options.shortcutIterations
 % Reserve a tenth of the active deadline, capped at one second.
 % A millisecond floor can consume the whole allowance after a fast first solution.
 if cp.Budget('remaining')<=reserve,break;end
 if failures>=options.shortcutFailures||toc(clock)>options.shortcutSeconds,break;end
 attempts=attempts+1;events=sort(rand(2,1))*length;q=cachedPose(cache,primitives,events);
 candidate=laumond.Shortest(connection,q(1,:),q(2,:),c.vehicle.kappa_max);newLength=sum(abs(candidate(:,1)));
 if diff(events)-newLength>options.improvementTolerance&&laumond.ArcsFree(q(1,:),candidate,c)
  before=parking.SlicePrimitives(primitives,0,events(1));after=parking.SlicePrimitives(primitives,events(2),length);
  primitives=[before;candidate;after];length=sum(abs(primitives(:,1)));accepted=accepted+1;failures=0;cache=arcCache(start,primitives);
  % Keep the last complete, collision-checked shortcut under a hard stop.
  cp.SaveNativePath(c,'LaumondRS',primitives);
  saved=cp.Incumbent('get');saved.diagnostics.primitives=primitives;
  saved.solver.shortening=struct('attempts',attempts,'accepted_shortcuts',accepted,...
   'initial_length',initialLength,'final_length',length,'time_s',toc(clock));
  cp.Incumbent('set',saved);
 else,failures=failures+1;
 end
end
catch err
 if strcmp(err.identifier,'CommonParking:BudgetExceeded')
  saved=cp.Incumbent('get');
  if ~isempty(saved)
   if ~isfield(saved.solver,'shortening')
    saved.solver.shortening=struct('initial_length',initialLength,'final_length',initialLength,'accepted_shortcuts',0);
   end
   saved.solver.shortening.attempts=attempts;
   saved.solver.shortening.time_s=toc(clock);
   cp.Incumbent('set',saved);
  end
 end
 rethrow(err);
end
info=struct('initial_length',initialLength,'final_length',length,'attempts',attempts,'accepted_shortcuts',accepted,'consecutive_failures',failures,'time_s',toc(clock));
saved=cp.Incumbent('get');
if ~isempty(saved)
 saved.solver.shortening=info;
 cp.Incumbent('set',saved);
end
end
function cache=arcCache(start,pp)
turn=pp(:,1).*pp(:,2);theta=start(3)+[0;cumsum(turn(1:end-1))];
dx=pp(:,1).*cos(theta);dy=pp(:,1).*sin(theta);curved=abs(pp(:,2))>1e-12;
dx(curved)=(sin(theta(curved)+turn(curved))-sin(theta(curved)))./pp(curved,2);
dy(curved)=-(cos(theta(curved)+turn(curved))-cos(theta(curved)))./pp(curved,2);
cache.q=[start(1)+[0;cumsum(dx(1:end-1))],start(2)+[0;cumsum(dy(1:end-1))],theta];
cache.ends=cumsum(abs(pp(:,1)));cache.starts=[0;cache.ends(1:end-1)];
end
function q=cachedPose(cache,pp,s)
index=discretize(s,[-inf;cache.ends(1:end-1);inf]);q=zeros(numel(s),3);
for j=1:numel(s)
 i=index(j);ds=sign(pp(i,1))*(s(j)-cache.starts(i));q(j,:)=parking.IntegratePrimitive(cache.q(i,:),ds,pp(i,2));q(j,3)=cache.q(i,3)+ds*pp(i,2);
end
end
