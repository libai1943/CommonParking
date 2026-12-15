function result=Plan(c)
% Yang & Meng (2003), Eqs. (10)-(13): interleaved neural dynamics and motion.
result=cp.EmptyResult('NeuralFieldParking',c.id,'path');
o=cp.Tune('NeuralFieldParking',struct('cellDivisor',20,'nHeading',24,'interpolate',false,'maximumTicks',5000));
root=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));fieldRoot=fullfile(root,'data','neural_field_1cm');if isfield(o,'cacheTag'),fieldRoot=fullfile(root,'data',o.cacheTag);end;custom=getenv('COMMONPARKING_NEURAL_CACHE');if ~isempty(custom),fieldRoot=custom;end;file=fullfile(fieldRoot,sprintf('Case%d.mat',c.id));
if isfile(file),stored=load(file,'data');data=stored.data;else,data=neuralfield.NeuralFieldTopology(c);end
assert(isequaln(data.vehicle,c.vehicle),'Neural topology vehicle mismatch.');
if ~data.valid,result.status.code='goal_configuration_blocked';return;end
near=data.target;
for layer=1:4
    active=find(any(data.weights(:,near),2));
    active=active(active<=data.count);
    near=union(near,active(~data.blocked(active)));
    if numel(near)>6,break;end
end
if numel(near)<=6
    data=neuralfield.NeuralFieldTopology(c,48);
end
N=data.count;activity=zeros(N+1,1);positive=zeros(N+1,1);positive(data.target)=100;
negative=[100*data.blocked;0];state=[c.task.x0 c.task.y0 c.task.theta0];start=state;
primitives=zeros(0,2);moves=0;waits=0;visits=zeros(N+1,1);
for tick=1:o.maximumTicks
 if cp.Budget('remaining')<.3,break;end
 excitation=positive+data.weights*max(activity,0);rate=10+excitation+negative;
 equilibrium=(excitation-negative)./rate;activity=equilibrium+(activity-equilibrium).*exp(-rate*.1);
 activity(end)=0;
 % Five neural steps per movement decision; no-ascent states continue evolving.
 if mod(tick,5),continue;end
 current=index(state);
 if ~isempty(primitives)&&norm(state(1:2)-data.goal(1:2))<=1.5*abs(data.actions(1,1))&&abs(atan2(sin(state(3)-data.goal(3)),cos(state(3)-data.goal(3))))<=2*data.headingStep
  calibrated=terminalLengths(start,primitives,data.goal,c);
  if ~isempty(calibrated)
   result.path=cp.PathFromArcs(start,calibrated,c.vehicle,.05);
   result.status=struct('success',true,'code','goal_cell_reached','message','Neural field action sequence reached the target neighborhood and retained its directions and steering while calibrating terminal lengths.');
   result.diagnostics=struct('neural_ticks',tick,'moves',moves,'waiting_decisions',waits,'cell_size_m',data.cellSize,'heading_count',data.nHeading,'primitives',calibrated,'original_actions',primitives);return
  end
 end
 if tick<30,waits=waits+1;continue;end
 choice=0;peak=0;
 scales=[1 .5 1.5];
 for scale=scales
  for action=1:6
   arc=data.actions(action,:);arc(1)=arc(1)*scale;candidate=parking.IntegratePrimitive(state,arc(1),arc(2));
   value=valueAt(candidate)*exp(-9*visits(index(candidate))-3*abs(scale-1));
   if value>peak&&laumond.ArcsFree(state,arc,c),choice=action;peak=value;next=candidate;selected=arc;end
  end
 end
 if choice==0
  waits=waits+1;if tick>150,break;end
  continue;
 end
 visits(current)=visits(current)+1;
 primitives(end+1,:)=selected;state=next;moves=moves+1;
 if moves>=130,break;end
end
result.status.code='neural_dynamics_stalled';result.status.message='No collision-free calibrated terminal sequence within the neural movement and planning limits.';
result.diagnostics=struct('neural_ticks',tick,'moves',moves,'waiting_decisions',waits,'heading_count',data.nHeading,'primitives',primitives);
 function id=index(pose)
  lattice=round((pose(1:2)-data.goal(1:2))/data.cellSize)+1-data.low;
  if any(lattice<1)||any(lattice>data.dim(1:2)),id=N+1;return;end
  heading=mod(round((pose(3)-data.goal(3))/data.headingStep),data.nHeading)+1;
  id=sub2ind(data.dim,lattice(1),lattice(2),heading);
 end
 function value=valueAt(pose)
  if ~o.interpolate,value=activity(index(pose));return;end
  u=[(pose(1:2)-data.goal(1:2))/data.cellSize+1-data.low,mod((pose(3)-data.goal(3))/data.headingStep,data.nHeading)+1];
  base=floor(u);fraction=u-base;value=0;
  for a=0:1,for b=0:1,for h=0:1
   node=base+[a b h];weight=prod((1-[a b h]).*(1-fraction)+[a b h].*fraction);
   if any(node(1:2)<1)||any(node(1:2)>data.dim(1:2)),v=0;else,node(3)=mod(node(3)-1,data.nHeading)+1;v=max(0,activity(sub2ind(data.dim,node(1),node(2),node(3))));end
   value=value+weight*v;
  end,end,end
 end

end
function adjusted=terminalLengths(start,actions,goal,scene)
adjusted=[];origin=start;
first=max(1,size(actions,1)-19);
for index=1:first-1
    origin=parking.IntegratePrimitive(origin,actions(index,1),actions(index,2));
end
tail=actions(first:end,:);
lengths=tail(:,1);
for iteration=1:12
    pose=origin;ends=zeros(numel(lengths),3);
    for index=1:numel(lengths)
        pose=parking.IntegratePrimitive(pose,lengths(index),tail(index,2));ends(index,:)=pose;
    end
    residual=(goal-pose)';residual(3)=atan2(sin(residual(3)),cos(residual(3)));
    if norm(residual)<1e-7
        tail(:,1)=lengths;
        if laumond.ArcsFree(origin,tail,scene),adjusted=[actions(1:first-1,:);tail];end
        return;
    end
    jacobian=[cos(ends(:,3))-tail(:,2).*(pose(2)-ends(:,2)),sin(ends(:,3))+tail(:,2).*(pose(1)-ends(:,1)),tail(:,2)]';
    change=jacobian'*((jacobian*jacobian'+1e-6*eye(3))\residual);
    lengths=sign(tail(:,1)).*max(.02,min(2*abs(tail(:,1)),sign(tail(:,1)).*(lengths+change)));
end
end
