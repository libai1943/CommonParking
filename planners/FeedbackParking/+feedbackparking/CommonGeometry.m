function g = CommonGeometry(c)
% Deterministic geometry adapter. No path is generated or tested here.
% Only the explicitly designed parallel/perpendicular/angled bays (1:4)
% have the single-bay, single-corner construction used in the paper.
cp.Budget('check');
g = struct('applicable',false,'reason','','origin',[c.task.xf,c.task.yf], ...
    'T',eye(2),'corner',[NaN,NaN],'target_x',NaN,'bounds',nan(2), ...
    'initial_exit_direction',1,'initial_start_direction',1, ...
    'ready_reference','center','source','deterministic_common_geometry_adapter', ...
    'corner_obstacle_index',NaN,'corner_vertex_index',NaN, ...
    'working_bounds_are_physical',false,'assumption_note','');
if ~ismember(c.id,1:4)
    reasons={ ...
      'Four independently rotated neighboring cars form a pocket without a declared single quadrangular bay mouth.', ...
      'Staggered entrance pillars create multiple local obstacle corners beyond the source single-corner extraction.', ...
      'An end wall and several skewed side-row vehicles do not define the source single quadrangular bay/aisle structure.', ...
      'A post enclosure has no pair of adjoining bay-side obstacles for the source corner-and-aisle construction.', ...
      'Two-sided approach alternatives and an extra pillar require an approach-selection rule absent from the source.', ...
      'The aisle-end wall and single side vehicle do not supply the two-neighbor aisle construction used by this adapter.', ...
      'The tandem carport and posts require traversal through another bay rather than the source single-bay extraction.', ...
      'An offset wall doorway requires an additional doorway transition not described by the source four-phase construction.'};
    if c.id>=5 && c.id<=12,g.reason=reasons{c.id-4};
    else,g.reason='No explicit source-compatible bay geometry was supplied.';end
    g.assumption_note='The method does not infer a homotopy route through multiple pockets, pillars, or offset doorways.';
    return;
end
q0=[c.task.x0,c.task.y0];hf=c.task.thetaf;
if ismember(c.id,[1,2])
    along=[cos(hf),sin(hf)];
else
    % Aisle direction perpendicular to the axial mean of the two neighboring
    % parked-vehicle long axes; this uses frozen polygons, not solver outcomes.
    axisAngle=zeros(1,2);
    for j=1:2
        ob=c.obstacle.obs{j};p=[ob.x(1:end-1)' ob.y(1:end-1)'];
        ed=p([2:end,1],:)-p;[~,ix]=max(sum(ed.^2,2));
        axisAngle(j)=atan2(ed(ix,2),ed(ix,1));
    end
    slotAngle=0.5*atan2(sum(sin(2*axisAngle)),sum(cos(2*axisAngle)));
    aisleAngle=slotAngle-pi/2;along=[cos(aisleAngle),sin(aisleAngle)];
    if dot(along,[cos(c.task.theta0),sin(c.task.theta0)])<0,along=-along;end
end
outward=[-along(2),along(1)];
if dot(q0-g.origin,outward)<0,outward=-outward;end
g.T=[outward;along];
% Permit a reflection: local curvature is mapped back by det(T).
points=zeros(0,2);candidates=zeros(0,5);
for j=1:c.obstacle.num_obs
    ob=c.obstacle.obs{j};p=[ob.x(1:end-1)' ob.y(1:end-1)'];
    local=(p-g.origin)*g.T';points=[points;local]; %#ok<AGROW>
    if mean(local(:,2))<=0,continue;end
    band=find(local(:,1)>=max(local(:,1))-c.vehicle.lb/2);
    [~,ix]=min(local(band,2));ix=band(ix);corner=local(ix,:);
    if corner(1)>0 && corner(2)>0
        candidates(end+1,:)=[norm(corner),corner,j,ix]; %#ok<AGROW>
    end
end
if isempty(candidates)
    g.reason='No outward-facing positive-aisle exit corner can be identified by the declared geometric rule.';return;
end
[~,i]=min(candidates(:,1));g.corner=candidates(i,2:3);
g.corner_obstacle_index=candidates(i,4);g.corner_vertex_index=candidates(i,5);
g.target_x=g.corner(1)+2.8*c.vehicle.lb/2;
start=(q0-g.origin)*g.T';points=[points;start;0,0];
pad=c.vehicle.length;
g.bounds=[min(points(:,1))-pad,max([points(:,1);g.target_x])+pad; ...
          min(points(:,2))-pad,max(points(:,2))+pad];
localHeading=g.T*[cos(hf);sin(hf)];
if localHeading(1)<-0.1,g.initial_exit_direction=-1;end
g.applicable=true;
g.reason='Explicit bay family with a reproducible neighboring-obstacle exit corner and a fixed aisle line.';
g.assumption_note=['Corner and aisle are adapters to skewed frozen polygons. ', ...
    'Aisle target is 2.8 half-widths beyond the corner; finite working bounds ', ...
    'enclose the inputs with one vehicle-length padding and are computational, ', ...
    'not claimed physical walls. Original theorem is not asserted for these scenes.'];
end
