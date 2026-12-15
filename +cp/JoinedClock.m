function [mesh,active]=JoinedClock(planner,entries,trajectory,starts,durations,planningCase)
total=trajectory.t(end);
times=linspace(0,total,400)';
stops=starts+durations;
owner=discretize(times,[-Inf;stops(1:end-1);Inf]);
fractions=max(0,min(1,(times-starts(owner))./durations(owner)));
poses=nan(400,3);
for phase=1:numel(entries)
    rows=find(owner==phase);
    if isempty(rows),continue;end
    entry=entries{phase};
    local=fractions(rows);
    switch planner
        case 'RITP'
            law=entry.velocity;
            distances=ritp.Basis(local*law.T,law.T,5,0)*law.coefficients;
            geometry=ritp.Geometry(entry.coefficients,distances,entry.problem.L,entry.gear,planningCase.vehicle.lw);
            poses(rows,:)=[geometry.x geometry.y geometry.theta];
        case 'DL_IAPS_PJSO'
            poses(rows,:)=dliaps.AtFractions(entry.path,entry.speed,local);
        otherwise
            error('Unknown joined-clock model.');
    end
end
mesh=cp.CollisionMesh({poses},total,'Global optimized trajectory time including stationary steering');
mesh.phase_owner=owner;
mesh.phase_fraction=fractions;
mesh.motion_start_s=starts;
mesh.motion_end_s=stops;
[~,gap]=parking.FootprintClearance(poses,planningCase,0);
mesh.contacts=find(gap<=0);
active=cell(size(entries));
for phase=1:numel(entries)
    active{phase}=unique(fractions(owner==phase&gap<=0));
end
end
