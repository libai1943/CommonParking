function out=ApplyBudget(out)
% Physical duration bounds and mathematical tolerances are not time budgets.
fields={'maxSeconds','maximumSeconds','globalSeconds','subdivisionSeconds', ...
 'searchSeconds','seconds','branchSeconds','maxWallSeconds','maxCpuSeconds', ...
 'circleSeconds','deformSeconds','firstSolutionSeconds','holonomicSeconds', ...
 'kinematicSeconds','maxOptimizationSeconds','refinementSeconds','shortcutSeconds', ...
 'smoothingSeconds'};
for j=1:numel(out)
 names=fieldnames(out(j));
 for k=1:numel(names)
  key=names{k};x=out(j).(key);
  if isstruct(x),out(j).(key)=cp.ApplyBudget(x);
  elseif ismember(key,{'clearance','hardClearance','geometricClearance','curveClearance','collisionClearance','obstacleMargin'})&&isscalar(x)&&isnumeric(x)
   out(j).(key)=.01;
  elseif ismember(key,fields)&&isscalar(x)&&isnumeric(x)
   % Reserve a small part of the same budget for export/validation.
   out(j).(key)=max(.001,min(x,cp.Budget('remaining')-.6));
  end
 end
end
end
