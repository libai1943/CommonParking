function o=UniformGeometryOptions(o)
% The full envelope has already been enlarged by PlanningCase. Eliminate
% duplicate user-tuned distance margins, retaining method cost/field ranges.
zero={'clearance','collisionMargin','obstacleMargin','hardClearance', ...
 'strictDistance','dualDistance','validationClearance','sideMirrorMargin', ...
 'buffer','curveClearance','margin','geometricClearance','collisionClearance'};
for name=fieldnames(o)'
 key=name{1};value=o.(key);
 if isstruct(value)&&isscalar(value),o.(key)=cp.UniformGeometryOptions(value);
 elseif any(strcmp(key,zero))&&isnumeric(value)&&isscalar(value),o.(key)=0;
 end
end
if isfield(o,'strictDistance'),o.strictDistance=1e-6;end
if isfield(o,'safetyPseudodistance'),o.safetyPseudodistance=1e-6;end
if isfield(o,'areaMargin'),o.areaMargin=.01;end
end
