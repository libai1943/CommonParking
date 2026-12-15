function out=ApplyBudget(out)
% Only computation budgets are capped; geometric margins and physics are untouched.
fields={'maxSeconds','maximumSeconds','globalSeconds','subdivisionSeconds', ...
 'searchSeconds','seconds','branchSeconds','maxWallSeconds','maxCpuSeconds', ...
 'circleSeconds','deformSeconds','firstSolutionSeconds','holonomicSeconds', ...
 'kinematicSeconds','maxOptimizationSeconds','refinementSeconds','shortcutSeconds','smoothingSeconds'};
for j=1:numel(out)
 for f=fieldnames(out(j))'
  key=f{1};x=out(j).(key);
  if isstruct(x),out(j).(key)=cp.ApplyBudget(x);
  elseif ismember(key,fields)&&isscalar(x)&&isnumeric(x)
   out(j).(key)=max(.001,min(x,cp.Budget('remaining')-min(1.5,.025*cp.Budget('remaining')+.01)));
  end
 end
end
end
