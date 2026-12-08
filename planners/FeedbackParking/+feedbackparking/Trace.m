function tr = Trace(q,kappa,U,mode,c,g,o)
% Forward simulation of the source equations, in the paper's local frame.
% q=[xn,yn,psi]; U is +1/-1 normalized signed speed; kappa is an
% unsaturated internal state for the line controller (source Eq.5/8).
cp.Budget('check');
timer=tic;v=c.vehicle;kapmax=tan(v.phimax)/v.lw;
tr=struct('success',false,'code','not_run','q',q,'kappa',kappa, ...
    'gear',zeros(0,1),'ds',zeros(0,1),'switch_count',0, ...
    'minimum_sample_gap',Inf,'length',0,'source_mode',mode, ...
    'initial_gamma',NaN,'minimum_tangent_distance',Inf);
lastSwitch=-Inf;readyStraight=false;distance=0;
for n=1:ceil(o.maxLength/o.step)
    if toc(timer)>o.maxCpuSeconds,tr.code='simulation_time_limit';break;end
    if strcmp(mode,'line')
        err=atan2(sin(q(3)-pi/2),cos(q(3)-pi/2));
        if abs(q(1)-g.target_x)<o.linePositionTolerance && abs(err)<o.lineHeadingTolerance
            tr.success=true;tr.code='line_reached';break;
        end
    else
        [gamma,tangentDistance,valid]=los(q,g);
        if ~valid,tr.code='invalid_corner_geometry';break;end
        if isnan(tr.initial_gamma),tr.initial_gamma=gamma;end
        tr.minimum_tangent_distance=min(tr.minimum_tangent_distance,tangentDistance);
        if abs(gamma)<o.losTolerance,readyStraight=true;end
        if readyStraight
            offset=v.length/2-v.lr;
            if strcmp(g.ready_reference,'front'),offset=v.lw+v.lf;end
            ref=q(1:2)+offset*[cos(q(3)),sin(q(3))];
            % At closest approach the designated reference lies on the
            % avoidance-circle tangent. Paper p.8 selects center/front.
            if U*dot(g.corner-ref,[cos(q(3)),sin(q(3))])<=0
                tr.success=true;tr.code='ready_position_reached';break;
            end
        end
    end
    state=[q,kappa];
    if strcmp(mode,'los')
        if readyStraight,kappa=0;else,kappa=-o.K*gamma*U;end
        state(4)=kappa;
        % Source Phase 1 permits steering discontinuities, including cusps.
        tr.kappa(end)=max(-kapmax,min(kapmax,kappa));
    end
    f=@(z) rhs(z,U,mode,readyStraight,g,o,kapmax);
    half=rk4(state,o.step/2,f);next=rk4(half,o.step/2,f);
    [safe,gap]=clearPose([half(1:3);next(1:3)],c,g,o.clearance);
    if ~safe
        if distance-lastSwitch<o.minimumDwellDistance
            tr.code='switching_dwell_unavailable';break;
        end
        U=-U;lastSwitch=distance;tr.switch_count=tr.switch_count+1;
        if tr.switch_count>o.maxSwitches,tr.code='switch_limit';break;end
        continue;
    end
    q=next(1:3);kappa=next(4);distance=distance+o.step;
    tr.q(end+1,:)=q;tr.kappa(end+1,1)=max(-kapmax,min(kapmax,kappa)); %#ok<AGROW>
    tr.gear(end+1,1)=U;tr.ds(end+1,1)=o.step; %#ok<AGROW>
    tr.minimum_sample_gap=min(tr.minimum_sample_gap,min(gap));
end
tr.length=distance;
if strcmp(tr.code,'not_run'),tr.code='path_length_limit';end
tr.internal_kappa_final=kappa;
end

function d=rhs(z,U,mode,straight,g,o,kapmax)
if strcmp(mode,'line')
    k=z(4);e=atan2(sin(z(3)-pi/2),cos(z(3)-pi/2));
    rho=o.K1*(z(1)-g.target_x)-o.K2*sin(e)*U-o.K3*k;
else
    rho=0;
    if straight,k=0;else,[gamma,~,valid]=los(z(1:3),g);if ~valid,k=NaN;else,k=-o.K*gamma*U;end;end
end
d=[cos(z(3))*U,sin(z(3))*U,max(-kapmax,min(kapmax,k))*U,rho];
end

function z=rk4(z,h,f)
a=f(z);b=f(z+h*a/2);d=f(z+h*b/2);e=f(z+h*d);z=z+h*(a+2*b+2*d+e)/6;
end

function [gamma,d,valid]=los(q,g)
vec=g.corner-q(1:2);S=norm(vec);valid=S>g.corner_radius+1e-8;
if ~valid,gamma=NaN;d=NaN;return;end
beta=atan2(vec(2),vec(1));alpha=asin(g.corner_radius/S);
angle=beta-alpha;
% The paper defines the acute longitudinal-line/LOS angle (p.7).
raw=q(3)-angle;gamma=0.5*atan2(sin(2*raw),cos(2*raw));
d=sqrt(S*S-g.corner_radius*g.corner_radius);
end

function [ok,gap]=clearPose(q,c,g,margin)
[ok,gap]=parking.FootprintClearance(q,c,margin);
if any(~isfinite(q),'all'),ok=false;gap=-Inf;return;end
for i=1:size(q,1)
    p=parking.VehiclePolygon(q(i,:),c.vehicle);
    bounded=all(p(:,1)>g.bounds(1,1)+margin & p(:,1)<g.bounds(1,2)-margin & ...
        p(:,2)>g.bounds(2,1)+margin & p(:,2)<g.bounds(2,2)-margin);
    ok=ok&&bounded;
end
end
