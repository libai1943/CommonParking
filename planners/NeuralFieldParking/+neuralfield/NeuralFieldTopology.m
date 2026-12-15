function data=NeuralFieldTopology(c,headingCount)
% Source Eq. (10)-(12): six directional kinematic neighbors and weights.
start=[c.task.x0 c.task.y0 c.task.theta0];goal=[c.task.xf c.task.yf c.task.thetaf];
radius = c.vehicle.turning_radius_min;
o=cp.Tune('NeuralFieldParking',struct('cellDivisor',20,'nHeading',24));
cellSize = radius/o.cellDivisor;
nHeading = o.nHeading;
if nargin>1,nHeading=headingCount;end
headingStep = 2*pi/nHeading;
mileage = radius*headingStep;
actions = [mileage*[1;1;1;-1;-1;-1], c.vehicle.kappa_max*[0;1;-1;0;1;-1]];
xy = [start(1:2);goal(1:2)];
cp.Budget('check');
for o = 1:c.obstacle.num_obs
    boundary = c.obstacle.obs{o};
    xy = [xy;boundary.x(:),boundary.y(:)]; %#ok<AGROW>
end
low = floor((min(xy)-2-goal(1:2))/cellSize);
high = ceil((max(xy)+2-goal(1:2))/cellSize);
dim = [high-low+1 nHeading];
[ix,iy,ih] = ndgrid(low(1):high(1),low(2):high(2),0:nHeading-1);
q = [goal(1)+cellSize*ix(:),goal(2)+cellSize*iy(:),goal(3)+headingStep*ih(:)];
[~,gap] = parking.FootprintClearance(q,c,0);
blocked = gap<=0;
ix = ix(:)+1-low(1);
iy = iy(:)+1-low(2);
ih = ih(:);
neighbors = zeros(size(q,1),6);
weights = zeros(size(neighbors));
cp.Budget('check');
for a = 1:6
    ds = actions(a,1);
    kappa = actions(a,2);
    nextTheta = q(:,3)+ds*kappa;
    if kappa==0
        dx = round(ds*cos(q(:,3))/cellSize);
        dy = round(ds*sin(q(:,3))/cellSize);
    else
        dx = round((sin(nextTheta)-sin(q(:,3)))/(kappa*cellSize));
        dy = round((cos(q(:,3))-cos(nextTheta))/(kappa*cellSize));
    end
    nx = ix+dx;
    ny = iy+dy;
    in = nx>=1 & nx<=dim(1) & ny>=1 & ny<=dim(2);
    neighbors(in,a) = sub2ind(dim,nx(in),ny(in),mod(ih(in)+round(ds*kappa/headingStep),nHeading)+1);
    distance = hypot(dx,dy);
    active = in & distance>0 & distance<=6;
    weights(active,a) = 1./distance(active);
end
target = index(goal);

% The exterior sentinel has zero positive activity.
neighbors(neighbors==0) = size(q,1)+1;

N=size(q,1);rows=repmat((1:N)',1,6);
W=sparse(rows(:),neighbors(:),weights(:),N+1,N+1);
data=struct('cellSize',cellSize,'headingStep',headingStep,'nHeading',nHeading, ...
 'topology_options',o,'low',low,'dim',dim,'goal',goal,'actions',actions,'target',target, ...
 'count',N,'weights',W,'blocked',blocked,'vehicle',c.vehicle,'valid',~blocked(target));
    function id = index(pose)
        lattice = round((pose(1:2)-goal(1:2))/cellSize)+1-low;
        if any(lattice<1) || any(lattice>dim(1:2))
            id = size(q,1)+1;
        else
            heading = mod(round((pose(3)-goal(3))/headingStep),nHeading)+1;
            id = sub2ind(dim,lattice(1),lattice(2),heading);
        end
    end
end
