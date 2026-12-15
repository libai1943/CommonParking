function [z,info]=Optimize(z0,lower,upper,c,gears,o)
cp.Budget('check');
timer=tic;lastZ=[];lastCost=[];lastConstraint=[];history=zeros(0,3);
settings=optimoptions('fmincon','Algorithm','interior-point','Display','none','MaxIterations',o.maxIterations, ...
 'MaxFunctionEvaluations',o.maxEvaluations,'ConstraintTolerance',1e-6,'OptimalityTolerance',1e-6, ...
 'StepTolerance',1e-9,'FiniteDifferenceType','forward','OutputFcn',@stop);
upper=[upper;.998*c.vehicle.kappa_max;o.curvatureDerivativeMax];
lower=[lower;0;0];
z0=[z0;upper(end-1:end)];
[solution,~,flag,output]=fmincon(@objective,z0,[],[],[],[],lower,upper,@constraints,settings);
[~,violations]=eta3.Measure(solution,c,gears,o);
residual=max([0;violations;lower-solution;solution-upper]);
restart=struct('attempted',false);
epigraphBounds=solution(end-1:end);z=solution(1:end-2);
[cost,physical,values]=eta3.Measure(z,c,gears,o);
residual=max([residual;physical]);
info=struct('success',flag>0&&residual<=1e-6,'exitflag',flag,'message',output.message, ...
 'iterations',output.iterations,'epigraph_bounds',epigraphBounds,'function_evaluations',output.funcCount, ...
 'maximum_violation',residual,'objective',cost,'objectives',values,'history',history,'restart',restart);
 function update(candidate)
  if ~isequal(candidate,lastZ)
   [lastCost,lastConstraint]=eta3.Measure(candidate,c,gears,o);
   lastZ=candidate;
  end
 end
 function cost=objective(candidate)
  update(candidate);cost=lastCost;
 end
 function [inequality,equality]=constraints(candidate)
  update(candidate);
  inequality=lastConstraint(:);
  equality=[];
 end
 function halted=stop(~,values,state)
  halted=toc(timer)>o.maxSeconds||cp.Budget('remaining')<3;
  if strcmp(state,'iter'),history(end+1,:)=[values.iteration,values.fval,values.constrviolation];end
 end
end
