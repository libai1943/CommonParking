function rule = Calibrate(start,goal,vehicle,o)
% Inverse calibration of Tan et al.'s fixed straight/reverse/reverse template.
% The paper's regression coefficients are NOT reused for a different vehicle.
% This is an explicitly disclosed common-bicycle-model adapter.
cp.Budget('check');
rule = struct('success',false,'code','not_calibrated','message','', ...
    'primitives',zeros(0,2),'critical_angle',NaN,'radius',NaN, ...
    'forward_distance',NaN,'side',0,'local_goal',zeros(1,2), ...
    'start_heading',start(3),'switch_pose',[],'critical_pose',[]);
headingError = atan2(sin(goal(3)-start(3)),cos(goal(3)-start(3)));
if abs(headingError)>o.headingTolerance
    rule.code='unsupported_heading';
    rule.message='The fixed RSS rule requires parallel initial and terminal headings.';
    return;
end
e=[cos(start(3)),sin(start(3))]; n=[-e(2),e(1)];
displacement=goal(1:2)-start(1:2);
longitudinal=dot(displacement,e); lateral=dot(displacement,n);
rule.local_goal=[longitudinal,lateral];
radius=vehicle.lw/tan(o.steeringMagnitude); rule.radius=radius;
if ~isfinite(radius)||radius<=0
    rule.code='invalid_steering';rule.message='A finite nonzero steering magnitude is required.';return;
end
if abs(lateral)<=o.distanceTolerance
    rule.code='unsupported_lateral_shift';
    rule.message='This adapter covers lateral parallel-parking insertion, not degenerate collinear transport.';
    return;
end
cosAngle=1-abs(lateral)/(2*radius);
if cosAngle<cos(o.criticalAngleMax)-1e-12||cosAngle>1
    rule.code='unsupported_lateral_shift';
    rule.message='The required shift exceeds the two-turn RSS family with critical angle at most 90 degrees.';
    return;
end
angle=acos(max(-1,min(1,cosAngle)));
forwardDistance=longitudinal+2*radius*sin(angle);
rule.forward_distance=forwardDistance; rule.critical_angle=angle;
if forwardDistance<-o.distanceTolerance
    rule.code='unsupported_forward_preparation';
    rule.message='The RSS switching point lies behind the initial pose; its prescribed forward preparation cannot reach it.';
    return;
end
side=sign(lateral); rule.side=side;
primitives=[max(0,forwardDistance),0; -radius*angle,side/radius; -radius*angle,-side/radius];
primitives=primitives(abs(primitives(:,1))>1e-12,:);
rule.primitives=primitives;
rule.switch_pose=parking.IntegratePrimitive(start,max(0,forwardDistance),0);
rule.critical_pose=parking.IntegratePrimitive(rule.switch_pose,-radius*angle,side/radius);
rule.success=true;rule.code='calibrated';
rule.message='Three-action RSS rule calibrated to the common bicycle and specified terminal pose.';
end
