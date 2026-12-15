function [boxes,info] = DiscCorridors(c,reference,discs,options)
% ECC 2020 box expansion: up, left, down, right, fixed increment and limit.
n=numel(reference.x);d=discs.count;o=discs.offsets;
ct=cos(reference.theta);st=sin(reference.theta);
x=reference.x+ct*o(:,1)'-st*o(:,2)';
y=reference.y+st*o(:,1)'+ct*o(:,2)';
flat=[x(:) x(:) y(:) y(:)];polygons=parking.PolygonData(c);
gap=cp.BoxObstacleDistance(flat,polygons)-discs.radius-options.clearance;
info=struct('success',false,'minimum_seed_disc_clearance',min(gap), ...
    'disc_count',d,'partition',discs.partition,'radius',discs.radius,'message','');
boxes=[];
% SpecifyLocalBoxes.m (ECC 2020, lines 12-81) moves the centre of an
% unexpandable box in 1 cm increments. At each radius test +x,-x,+y,-y
% in that order. The original seed pose and rigid body offsets stay fixed.
% Checking for one possible first edge is equivalent to any(lb) after
% expansion, since the box only grows. Batch independent disc/time pairs.
r=discs.radius+options.clearance;
first=flat; step=options.corridorStep;
pending=find(~canGrow(first,gap,polygons,r,step));
info.start_gap=min(gap(1:n:end));info.goal_gap=min(gap(n:n:end));
info.nudged_count=numel(pending);k=0;
directions=[1 1 0 0;-1 -1 0 0;0 0 1 1;0 0 -1 -1];
while ~isempty(pending)
    cp.Budget('check');k=k+1;
    q=numel(pending);
    trial=repmat(first(pending,:),4,1)+repelem(directions*(.01*k),q,1);
    trialGap=cp.BoxObstacleDistance(trial,polygons)-r;
    good=reshape(canGrow(trial,trialGap,polygons,r,step),q,4);
    [ok,dirIndex]=max(good,[],2);
    ix=find(ok);flat(pending(ix),:)=trial(ix+q*(dirIndex(ix)-1),:);
    pending=pending(~ok);
end
info.max_nudge_m=.01*k;
info.seed_displacements=reshape(flat(:,[1 3])-first(:,[1 3]),n,d,2);
active=true(n*d,4);lengths=zeros(n*d,4);
for sweep=1:ceil(options.corridorExtent/options.corridorStep)
    if ~any(active,'all'),break;end
    for side=[4 1 3 2]
        ids=find(active(:,side));if isempty(ids),continue;end
        trial=flat(ids,:);delta=options.corridorStep;
        if ismember(side,[1 3]),delta=-delta;end
        trial(:,side)=trial(:,side)+delta;
        safe=cp.BoxObstacleDistance(trial,polygons)>=discs.radius+options.clearance;
        active(ids(~safe),side)=false;
        accepted=ids(safe);flat(accepted,:)=trial(safe,:);
        lengths(accepted,side)=lengths(accepted,side)+abs(delta);
        active(lengths(:,side)>=options.corridorExtent-1e-10,side)=false;
    end
end
boxes=reshape(flat,[n d 4]);info.success=true;info.message='Fixed safe corridors constructed with the original centre relocation rule.';
end

function good=canGrow(flat,gap,polygons,r,step)
% Distance is 1-Lipschitz. A gap of at least one step guarantees a
% nonzero edge, while a negative gap rules out every expansion.
good=gap>=step;
ids=find(gap>=0 & ~good);
for side=[4 1 3 2]
    if isempty(ids),break;end
    b=flat(ids,:);shift=step;if side==1||side==3,shift=-step;end
    b(:,side)=b(:,side)+shift;
    ok=cp.BoxObstacleDistance(b,polygons)>=r;
    good(ids(ok))=true;ids=ids(~ok);
end
end
