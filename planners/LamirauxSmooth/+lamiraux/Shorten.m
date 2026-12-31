function [pieces,info]=Shorten(pieces,c,o)
cp.Budget('check');
clock=tic;initial=sum([pieces.length]);length=initial;attempts=0;failures=0;accepted=0;
fullBudget=cp.Budget('full');
while fullBudget || attempts<o.shortcutIterations
 if fullBudget
  cp.Budget('check');
 elseif cp.Budget('remaining')<=cp.Budget('reserve') || failures>=o.shortcutFailures || toc(clock)>o.shortcutSeconds
  break
 end
 attempts=attempts+1;events=sort(rand(2,1))*length;q=lamiraux.PathPose(pieces,events);
 [candidate,ok]=lamiraux.Steer(q(1,:),q(2,:),c,o);
 if ok&&~isempty(candidate)&&sum([candidate.length])<diff(events)-o.improvementTolerance
  trial=[lamiraux.Slice(pieces,0,events(1)),candidate,lamiraux.Slice(pieces,events(2),length)];
  trialLength=sum([trial.length]);
  if trialLength>=length-o.improvementTolerance,failures=failures+1;continue;end
  pieces=trial;length=trialLength;accepted=accepted+1;failures=0;
  % The locally certified pieces can be used if another shortcut times out.
  saved=cp.Incumbent('get');
  if ~isempty(saved)&&strcmp(saved.planner,'LamirauxSmooth')&&saved.case_id==c.id
   progress=struct('attempts',attempts,'accepted_shortcuts',accepted,...
    'initial_length',initial,'final_length',length,'time_s',toc(clock));
   lamiraux.CommitPath(c,saved,pieces,o,progress);
  end
 else,failures=failures+1;
 end
end
info=struct('initial_length',initial,'final_length',length,'attempts',attempts,'accepted_shortcuts',accepted,'consecutive_failures',failures,'time_s',toc(clock));
end
