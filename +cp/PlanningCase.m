function p=PlanningCase(c)
% One common 1 cm four-sided planning envelope; physical car is unchanged.
% Tracking and evaluation always reload the original case with LoadCase.
if isfield(c,'planning_body_buffer_m')
 assert(c.planning_body_buffer_m==.01);p=c;return;
end
p=c;p.physical_vehicle=c.vehicle;p.planning_body_buffer_m=.01;
p.vehicle.lf=c.vehicle.lf+.01;p.vehicle.lr=c.vehicle.lr+.01;
p.vehicle.lb=c.vehicle.lb+.02;p.vehicle.length=c.vehicle.length+.02;
end
