function [safe,info] = Certify(start,primitives,c,o)
% Conservative continuous-arc certificate using the common full-body test.
% A separating-axis gap at the interval midpoint is a lower bound on distance.
% A corner travels at most (1+rho*abs(kappa))*ds from that midpoint.
cp.Budget('check');
v=c.vehicle; rho=hypot(max(v.lw+v.lf,v.lr),v.lb/2);
info=struct('samples',0,'minimum_sample_gap',Inf,'certified',false, ...
    'collision_detected',false,'unresolved_intervals',0,'clearance',o.clearance);
safe=true; pose=start;
for j=1:size(primitives,1)
    signedLength=primitives(j,1); length=abs(signedLength);
    kappa=primitives(j,2); direction=sign(signedLength);
    count=max(1,ceil(length/o.collisionInitialSpacing));
    edges=linspace(0,length,count+1)';
    q=parking.IntegratePrimitive(pose,direction*edges,kappa);
    [~,gap]=parking.FootprintClearance(q,c,0);
    info.samples=info.samples+numel(gap);
    info.minimum_sample_gap=min(info.minimum_sample_gap,min(gap));
    if any(gap<=o.clearance)
        safe=false;info.collision_detected=true;return;
    end
    pending=[edges(1:end-1),edges(2:end),zeros(count,1)];
    while ~isempty(pending)
        middle=(pending(:,1)+pending(:,2))/2;
        q=parking.IntegratePrimitive(pose,direction*middle,kappa);
        [~,gap]=parking.FootprintClearance(q,c,0);
        info.samples=info.samples+numel(gap);
        info.minimum_sample_gap=min(info.minimum_sample_gap,min(gap));
        if any(gap<=o.clearance)
            safe=false;info.collision_detected=true;return;
        end
        bound=(pending(:,2)-pending(:,1))/2*(1+rho*abs(kappa));
        uncertain=gap<=o.clearance+bound;
        if ~any(uncertain),break;end
        pending=pending(uncertain,:);middle=middle(uncertain);
        exhausted=(pending(:,2)-pending(:,1)<=o.collisionMinimumSpacing)| ...
            pending(:,3)>=o.collisionMaximumDepth;
        if any(exhausted)
            safe=false;info.unresolved_intervals=nnz(exhausted);return;
        end
        depth=pending(:,3)+1;
        pending=[pending(:,1),middle,depth;middle,pending(:,2),depth];
    end
    pose=parking.IntegratePrimitive(pose,signedLength,kappa);
end
info.certified=true;
end
