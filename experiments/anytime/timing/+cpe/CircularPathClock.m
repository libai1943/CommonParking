function q=CircularPathClock(c,raw,N)
% Time the submitted circular arcs by uninterrupted forward/reverse runs.
% At a change of curvature in motion, phi is the geometric steering target.
% Its ordinary derivative is zero inside an arc. A jump is not an actuator command.
cp.Budget('check');
v=c.vehicle;P=raw.primitives(abs(raw.primitives(:,1))>1e-10,:);
assert(~isempty(P)&&size(P,2)==2&&all(isfinite(P),'all'),'Invalid circular primitives.');
% Collapse redundant arc boundaries before splitting on the sign of travel.
arcs=zeros(size(P));m=0;
for j=1:size(P,1)
 if m && sign(arcs(m,1))==sign(P(j,1)) && abs(arcs(m,2)-P(j,2))<1e-10
  arcs(m,1)=arcs(m,1)+P(j,1);
 else
  m=m+1;arcs(m,:)=P(j,:);
 end
end
arcs=arcs(1:m,:);cuts=[1;find(diff(sign(arcs(:,1)))~=0)+1;m+1];
pose=[c.task.x0 c.task.y0 c.task.theta0];clock=0;last=0;phases={};
for j=1:numel(cuts)-1
 run=arcs(cuts(j):cuts(j+1)-1,:);gear=sign(run(1,1));
 next=atan(v.lw*run(1,2));duration=abs(next-last)/v.wmax;
 if duration>1e-10
  phases{end+1}=struct('type','steer','start',clock,'duration',duration,'pose',pose,'from',last,'to',next); %#ok<AGROW>
  clock=clock+duration;
 end
 speed=v.v_forward;if gear<0,speed=v.v_reverse;end
 L=sum(abs(run(:,1)));profile=cpe.LongitudinalProfile(L,speed,v.a_accel,v.a_brake);
 phases{end+1}=struct('type','move','start',clock,'duration',profile.tf,'pose',pose,'profile',profile,'gear',gear,'arcs',run); %#ok<AGROW>
 clock=clock+profile.tf;last=atan(v.lw*run(end,2));
 pose=cp.ArcPose(pose,run,L);
end
% Keep the mean sample spacing at or below 20 ms on long maneuvers.
% Allocate samples within each phase while retaining every gear change.
N=max(N,ceil(clock/.02)+1);
durations=cellfun(@(a)a.duration,phases)';K=numel(phases);
assert(K<N,'More reference times are required to include the reversal and steering events.');
want=durations/sum(durations)*(N-1-K);parts=floor(want)+1;
[~,order]=sort(want-floor(want),'descend');extra=N-1-sum(parts);parts(order(1:extra))=parts(order(1:extra))+1;
% Endpoints of a motion phase both have zero speed. Its sign needs at
% least one interior sample. Keep the existing knots of every other phase.
moving=cellfun(@(a)strcmp(a.type,'move'),phases)';
parts(moving & parts==1)=2;
N=1+sum(parts);
% Each stop is an explicit node, independent of the path's sampling density.
t=zeros(N,1);z=zeros(N,7);offset=1;
for j=1:K
 phase=phases{j};idx=offset:offset+parts(j);
 local=(0:parts(j))'/parts(j)*phase.duration;t(idx)=phase.start+local;
 if strcmp(phase.type,'steer')
  z(idx,1:3)=repmat(phase.pose,numel(idx),1);z(idx,4)=0;
  z(idx,5)=phase.from+(phase.to-phase.from)*local/phase.duration;
  z(idx,6)=0;z(idx,7)=(phase.to-phase.from)/phase.duration;
 else
  [distance,speed,accel]=cpe.LongitudinalAt(phase.profile,local);
  [pos,kappa]=cp.ArcPose(phase.pose,phase.arcs,distance);
  z(idx,:)=[pos,phase.gear*speed,atan(v.lw*kappa),phase.gear*accel,zeros(numel(idx),1)];
 end
 offset=idx(end);
end
z([1 end],4)=0;z(1,5)=0;
assert(all(diff(t)>0)&&all(isfinite(z),'all'),'Invalid circular path clock.');
q=struct('t',t,'x',z(:,1),'y',z(:,2),'theta',z(:,3),'v',z(:,4), ...
 'phi',z(:,5),'a',z(:,6),'omega',z(:,7),'geometric_steering',true);
end
