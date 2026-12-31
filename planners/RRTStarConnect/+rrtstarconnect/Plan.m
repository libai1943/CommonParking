function result = Plan(c)
% Klemm et al. (2015), Sec. III, Algorithms 5, 7 and 8.
result = cp.EmptyResult('RRTStarConnect',c.id,'path');
start = [c.task.x0 c.task.y0 c.task.theta0];
goal = [c.task.xf c.task.yf c.task.thetaf];
radius = c.vehicle.turning_radius_min;
curvature = c.vehicle.kappa_max;
rs = reedsSheppConnection('MinTurningRadius',radius,'ReverseCost',1);
previous = rng;
restore = onCleanup(@()rng(previous)); %#ok<NASGU>
rng(cp.TrialSeed(150130+c.id),'twister');
allXY = [start(1:2);goal(1:2)];
cp.Budget('check');
for obstacle = 1:c.obstacle.num_obs
    boundary = c.obstacle.obs{obstacle};
    allXY = [allXY;boundary.x(:),boundary.y(:)]; %#ok<AGROW>
end
low = min(allXY,[],1)-3;
high = max(allXY,[],1)+3;
stepLimit = 1.5*radius;
gamma = 5*radius;
clock = tic;
wallLimit = max(.001,min(99,cp.Budget('remaining')-.6));
iterationLimit = 10000;
trees = {treeAt(start),treeAt(goal)};
meet = zeros(0,2);
firstConnection = [];
cp.Budget('check');
fullBudget=cp.Budget('full');retainedCost=Inf;iteration=0;
while fullBudget || iteration<iterationLimit
    if fullBudget
        cp.Budget('check');
    elseif toc(clock)>=wallLimit||cp.Budget('expired')
        break
    end
    iteration=iteration+1;
    a = 1+mod(iteration-1,2);
    b = 3-a;
    sample = [low+(high-low).*rand(1,2),2*pi*rand-pi];
    if ~parking.FootprintClearance(sample,c,0),continue;end
    [trees{a},new,~] = extend(trees{a},sample,a);
    if new==0,continue;end
    target = trees{a}.q(new,:);
    while fullBudget || (toc(clock)<wallLimit&&~cp.Budget('expired'))
        cp.Budget('check');
        [trees{b},next,reached] = extend(trees{b},target,b);
        if next==0,break;end
        if reached
            pair = zeros(1,2);
            pair([a b]) = [new next];
            meet(end+1,:) = pair; %#ok<AGROW>
            retain(trees{1},trees{2});
            break
        end
    end
end
result.diagnostics = struct('iterations',iteration,'nodes',[size(trees{1}.q,1) size(trees{2}.q,1)], ...
    'meeting_count',size(meet,1),'first_connection_s',firstConnection);
if isempty(meet)
    result.status.code = 'no_bidirectional_connection';
    result.status.message = 'The finite search found no common vertex before its resource limit.';
    return
end
joinCost = trees{1}.cost(meet(:,1))+trees{2}.cost(meet(:,2));
[best,index] = min(joinCost);
before = rootPath(trees{1},meet(index,1));
after = flipud(rootPath(trees{2},meet(index,2)));
after(:,1) = -after(:,1);
primitives = [before;after];
cfg = BenchmarkConfig();
result.path = cp.PathFromArcs(start,primitives,c.vehicle,cfg.output.path_spacing_max_m);
last = [result.path.x(end),result.path.y(end),result.path.theta(end)];
assert(norm(last(1:2)-goal(1:2),inf)<1e-6 && ...
    abs(atan2(sin(last(3)-goal(3)),cos(last(3)-goal(3))))<1e-6);
assert(laumond.ArcsFree(start,primitives,c),'Joined path must preserve swept-body clearance.');
result.solver.success=true;result.solver.native_cost=best;
result.diagnostics.arc_length = best;
result.diagnostics.primitives = primitives;
result.status = struct('success',true,'code','path_found', ...
    'message','Bidirectional extension and rewiring produced a checked path.');

    function retain(leftTree,rightTree)
        % A cheaper route can result from rewiring an existing meeting even
        % when the current sample never creates a new connection.
        if isempty(meet),return;end
        costs=leftTree.cost(meet(:,1))+rightTree.cost(meet(:,2));
        [value,pick]=min(costs);
        if value>=retainedCost-1e-10,return;end
        left=rootPath(leftTree,meet(pick,1));
        right=flipud(rootPath(rightTree,meet(pick,2)));right(:,1)=-right(:,1);
        config=BenchmarkConfig();saved=result;
        saved.path=cp.PathFromArcs(start,[left;right],c.vehicle,config.output.path_spacing_max_m);
        x=saved.path;
        err=[x.x(end),x.y(end),x.theta(end)]-goal;
        err(3)=atan2(sin(err(3)),cos(err(3)));
        if ~all(isfinite(err))||max(abs(err))>=1e-6||~laumond.ArcsFree(start,x.geometry.primitives,c)
            return
        end
        if isempty(firstConnection),firstConnection=toc(clock);end
        saved.status=struct('success',true,'code','native_incumbent','message','Verified tree connection retained.');
        saved.solver.success=true;saved.solver.native_cost=value;
        saved.diagnostics=struct('iterations',iteration,'nodes',[size(leftTree.q,1) size(rightTree.q,1)], ...
            'meeting_count',size(meet,1),'first_connection_s',firstConnection, ...
            'arc_length',value,'primitives',x.geometry.primitives);
        cp.Budget('check');
        cp.Incumbent('set',saved);cp.Budget('first');retainedCost=value;
    end

    function t = treeAt(q)
        t = struct('q',q,'parent',0,'cost',0,'arcs',{{zeros(0,2)}});
    end

    function p = rootPath(t,leaf)
        p = zeros(0,2);
        cp.Budget('check');
        while t.parent(leaf)>0
            p = [t.arcs{leaf};p]; %#ok<AGROW>
            leaf = t.parent(leaf);
        end
    end

    function bound = lowerBound(poses,q)
        angles = atan2(sin(poses(:,3)-q(3)),cos(poses(:,3)-q(3)));
        bound = max(vecnorm(poses(:,1:2)-q(1:2),2,2),radius*abs(angles));
    end

    function [t,node,reached] = extend(t,q,side)
        node = 0;
        reached = false;
        [lower,idx] = sort(lowerBound(t.q,q));
        if lower(1)<1e-9
            node = idx(1);
            reached = true;
            return
        end
        length = inf;
        cp.Budget('check');
        for n = 1:numel(idx)
            if lower(n)>=length,break;end
            candidate = laumond.Shortest(rs,t.q(idx(n),:),q,curvature);
            d = sum(abs(candidate(:,1)));
            if d<length
                length = d;
                original = idx(n);
                edge = candidate;
            end
        end
        reached = length<=stepLimit;
        if ~reached
            remaining = stepLimit;
            q = t.q(original,:);
            cp.Budget('check');
            for block = 1:size(edge,1)
                distance = min(abs(edge(block,1)),remaining);
                edge(block,1) = sign(edge(block,1))*distance;
                q = parking.IntegratePrimitive(q,edge(block,1),edge(block,2));
                remaining = remaining-distance;
                if remaining<=1e-10
                    edge = edge(1:block,:);
                    break
                end
            end
        end
        if ~laumond.ArcsFree(t.q(original,:),edge,c),return;end
        n = size(t.q,1)+1;
        range = min(gamma*(log(n)/n)^(1/3),stepLimit);
        near = find(lowerBound(t.q,q)<=range);
        parent = original;
        chosen = edge;
        cost = t.cost(original)+sum(abs(edge(:,1)));
        arcs = cell(numel(near),1);
        cp.Budget('check');
        for j = 1:numel(near)
            v = near(j);
            if v==original
                arcs{j} = edge;
            else
                arcs{j} = laumond.Shortest(rs,t.q(v,:),q,curvature);
            end
            d = sum(abs(arcs{j}(:,1)));
            if d<=range && t.cost(v)+d<cost && laumond.ArcsFree(t.q(v,:),arcs{j},c)
                parent = v;
                cost = t.cost(v)+d;
                chosen = arcs{j};
            end
        end
        t.q(n,:) = q;
        t.parent(n,1) = parent;
        t.cost(n,1) = cost;
        t.arcs{n,1} = chosen;
        node = n;
        cp.Budget('check');
        for j = 1:numel(near)
            v = near(j);
            if v==parent || v==1,continue;end
            d = sum(abs(arcs{j}(:,1)));
            if d>range || t.cost(n)+d>=t.cost(v)-1e-9,continue;end
            rev = flipud(arcs{j});
            rev(:,1) = -rev(:,1);
            if ~laumond.ArcsFree(q,rev,c),continue;end
            delta = t.cost(n)+d-t.cost(v);
            t.parent(v) = n;
            t.arcs{v} = rev;
            pending = v;
            cp.Budget('check');
            while ~isempty(pending)
                if fullBudget,cp.Budget('check');end
                t.cost(pending) = t.cost(pending)+delta;
                pending = find(ismember(t.parent,pending));
            end
            if side==1,retain(t,trees{2});else,retain(trees{1},t);end
        end
    end
end
