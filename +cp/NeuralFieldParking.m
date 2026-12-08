function result=NeuralFieldParking(c)
% Yang & Meng (2003), Eqs. (10)-(13): interleaved neural dynamics and motion.
result=cp.EmptyResult('NeuralFieldParking',c.id,'path');
root=fileparts(fileparts(mfilename('fullpath')));file=fullfile(root,'data','neural_field',sprintf('Case%d.mat',c.id));
if isfile(file),stored=load(file,'data');data=stored.data;else,data=cp.NeuralFieldTopology(c);end
assert(isequaln(data.vehicle,c.vehicle),'Neural topology vehicle mismatch.');
if ~data.valid,result.status.code='goal_configuration_blocked';return;end
N=data.count;activity=zeros(N+1,1);positive=zeros(N+1,1);positive(data.target)=100;
negative=[100*data.blocked;0];state=[c.task.x0 c.task.y0 c.task.theta0];start=state;
primitives=zeros(0,2);moves=0;waits=0;
for tick=1:5000
 if cp.Budget('remaining')<.3,break;end
 excitation=positive+data.weights*max(activity,0);rate=10+excitation+negative;
 equilibrium=(excitation-negative)./rate;activity=equilibrium+(activity-equilibrium).*exp(-rate*.1);
 activity(end)=0;
 % Five neural steps per movement decision; no-ascent states continue evolving.
 if mod(tick,5),continue;end
 current=index(state);
 if current==data.target&&~isempty(primitives)
  result.path=cp.PathFromArcs(start,primitives,c.vehicle,.05);
  result.status=struct('success',true,'code','goal_cell_reached','message','Interleaved shunting activity and kinematic motion reached the target configuration cell.');
  result.diagnostics=struct('neural_ticks',tick,'moves',moves,'waiting_decisions',waits,'cell_size_m',data.cellSize,'primitives',primitives);return
 end
 choice=0;peak=activity(current);
 for action=1:6
  arc=data.actions(action,:);candidate=parking.IntegratePrimitive(state,arc(1),arc(2));value=activity(index(candidate));
  if value>peak&&laumond.ArcsFree(state,arc,c),choice=action;peak=value;next=candidate;end
 end
 if choice==0,waits=waits+1;continue;end
 primitives(end+1,:)=data.actions(choice,:);state=next;moves=moves+1; %#ok<AGROW>
end
result.status.code='neural_dynamics_budget';result.status.message='The evolving neural field did not reach the goal within the shared planning budget.';
result.diagnostics=struct('neural_ticks',tick,'moves',moves,'waiting_decisions',waits,'primitives',primitives);
 function id=index(pose)
  lattice=round((pose(1:2)-data.goal(1:2))/data.cellSize)+1-data.low;
  if any(lattice<1)||any(lattice>data.dim(1:2)),id=N+1;return;end
  heading=mod(round((pose(3)-data.goal(3))/data.headingStep),data.nHeading)+1;
  id=sub2ind(data.dim,lattice(1),lattice(2),heading);
 end
end
