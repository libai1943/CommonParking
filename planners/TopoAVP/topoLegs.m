function [arcs,legs]=topoLegs(c,q0,qf,route,atlas,o)
% The three independent queries are serialized for single-thread timing.
% Primary hybrid A* search is confined to the tube of selected topology
% tiles; both endpoint queries use separate local tile rectangles.
poses=[q0;route.start;route.finish;qf];arcs=[];legs=cell(3,1);
c.vehicle.kappa_max=c.vehicle.kappa_max*o.steeringRatio;
c.vehicle.turning_radius_min=1/c.vehicle.kappa_max;
geo=rmfield(hacg.Geometry(c),'canonical');
opt=struct('xyResolution',max(.10,min(.20,route.h)),'thetaResolution',pi/60, ...
 'step',.5,'collisionStep',.03,'clearance',o.clearance,'heuristicWeight',1.55, ...
 'switchPenalty',1.2,'reversePenalty',.1,'steeringChangePenalty',.7, ...
 'maxExpanded',9500,'maxSeconds',18,'analyticEvery',4,'steeringSamples',3, ...
 'variableStep',false,'nonholonomicHeuristic',true);
part=cell(3,1);
for j=[2 1 3]
 a=poses(j,:);b=poses(j+1,:);if norm(a-b)<1e-8,part{j}=zeros(0,2);continue;end
 if j==2,window=route.middle;pad=o.tube;else,window=[a(1:2);b(1:2)];pad=o.localExtent;end
 query=[min(window,[],1)-pad max(window,[],1)+pad];box=tileQuery(atlas.tree,query);
 if isempty(box),return;end
 sub=c;sub.task.x0=a(1);sub.task.y0=a(2);sub.task.theta0=a(3);
 sub.task.xf=b(1);sub.task.yf=b(2);sub.task.thetaf=b(3);
 geom=geo;geom.free=@(q,margin) insideTile(q,box,j==2,window,pad) && geo.free(q,margin);
 raw=parking.SearchHybridAStar(sub,opt,geom);
 legs{j}=struct('query',query,'tileEnvelope',box,'expanded',raw.expanded,'runtime',raw.runtime, ...
   'success',raw.success,'primitives',raw.primitives,'settings',opt);
 if ~raw.success,return;end
 part{j}=raw.primitives;
end
arcs=vertcat(part{:});
end
function ok=insideTile(q,box,tube,p,pad)
ok=all(q(:,1)>=box(1) & q(:,1)<=box(3) & q(:,2)>=box(2) & q(:,2)<=box(4));
if ok && tube
 d2=(q(:,1)-p(:,1)').^2+(q(:,2)-p(:,2)').^2;
 ok=all(min(d2,[],2)<=pad^2);
end
end
function box=tileQuery(tree,q)
ids=1;box=[];
for j=numel(tree):-1:1
 level=tree{j};B=level.rect;
 if j<numel(tree)
  ids=(ids(:)-1)*level.fanout+(1:level.fanout);ids=ids(ids<=size(B,1));
 end
 ids=ids(B(ids,1)<=q(3) & B(ids,2)<=q(4) & B(ids,3)>=q(1) & B(ids,4)>=q(2));
 if isempty(ids),return;end
end
box=[min(B(ids,1:2),[],1) max(B(ids,3:4),[],1)];
end

