function q=CurvatureTiming(c,p,N,spacing)
% Exact native geometry with a local steering-rate speed envelope. Constant
% acceleration intervals give the forward/backward minimum-time envelope
% for the fine, conservative interval speed bounds. Original path unchanged.
if nargin<4,spacing=.01;end
v=c.vehicle;g=p.native_curvature;u=g.controls;u=u(abs(u(:,1))>1e-12,:);
if strcmp(g.type,'hc'),bihc.EnsureNative();sample=@(s)hc_steer_mex('sample',g.start,u,s);
elseif strcmp(g.type,'hcr'),bhcr.EnsureNative();sample=@(s)hcr_steer_mex('sample',g.start,u,s);
else,ccp.EnsureNative();sample=@(s)cc_steer_mex('sample',g.start,u,s);end
rho=zeros(size(u,1),1);if size(u,2)==4,rho=u(:,4);end
len=abs(u(:,1));ends=[0;cumsum(len)];direction=sign(u(:,1));
kEnd=u(:,2)+len.*u(:,3)+.5*len.^2.*rho;
steeringJump=any(diff(direction)==0 & abs(kEnd(1:end-1)-u(2:end,2))>1e-8);
cuts=[1;find(diff(direction)~=0)+1;size(u,1)+1];
phases={};clock=0;phi=0;
for run=1:numel(cuts)-1
 left=cuts(run);right=cuts(run+1)-1;next=atan(v.lw*u(left,2));duration=abs(next-phi)/v.wmax;
 if duration>1e-10
  phases{end+1}=struct('type','steer','start',clock,'duration',duration,'s',ends(left),'from',phi,'to',next);clock=clock+duration; %#ok<AGROW>
 end
 mileage=ends(left);caps=[];owners=[];localStart=[];distances=[];
 for j=left:right
  sharpnessResolution=.01*(spacing/.01);
  count=max([2,ceil(len(j)/spacing),ceil(abs(rho(j))*len(j)/sharpnessResolution)]);
  % Keep primitive-local mileage for steering evaluation. Subtracting two
  % global mileages loses curvature precision on very short clothoids.
  local=linspace(0,len(j),count+1)';s=ends(j)+local;
  kappa=u(j,2)+local*u(j,3)+.5*rho(j)*local.^2;
  % The minimum local speed cap over an interval occurs at the point
  % nearest zero curvature. Keep both endpoint speeds below this cap.
  low=min(kappa(1:end-1),kappa(2:end));high=max(kappa(1:end-1),kappa(2:end));
  if abs(rho(j))>1e-12
   vertex=-u(j,3)/rho(j);at=local(1:end-1)<=vertex&local(2:end)>=vertex;
   value=u(j,2)+vertex*u(j,3)+.5*rho(j)*vertex^2;low(at)=min(low(at),value);high(at)=max(high(at),value);
  end
  minimum=max(0,max(low,-high));sharpness=u(j,3)+rho(j)*local;
  maximumSharpness=max(abs(sharpness(1:end-1)),abs(sharpness(2:end)));
  cap=repmat(v.vmax,numel(s)-1,1);
  cap=min(cap,v.wmax*(1+(v.lw*minimum).^2)./(v.lw*max(maximumSharpness,1e-12)));
  mileage=[mileage;s(2:end)];caps=[caps;cap]; %#ok<AGROW>
  owners=[owners;repmat(j,count,1)];localStart=[localStart;local(1:end-1)];distances=[distances;diff(local)]; %#ok<AGROW>
 end
 ds=distances;nodeCap=min([Inf;caps],[caps;Inf]);speed=nodeCap;speed([1 end])=0;
 for j=2:numel(mileage),speed(j)=min(speed(j),sqrt(speed(j-1)^2+2*v.a_accel*ds(j-1)));end
 for j=numel(mileage)-1:-1:1,speed(j)=min(speed(j),sqrt(speed(j+1)^2+2*v.a_brake*ds(j)));end
 dt=2*ds./(speed(1:end-1)+speed(2:end));assert(all(isfinite(dt))&&all(dt>0));
 phases{end+1}=struct('type','move','start',clock,'duration',sum(dt),'s',mileage,'v',speed,'times',[0;cumsum(dt)],'gear',direction(left), ...
  'ds',ds,'owners',owners,'localStart',localStart); %#ok<AGROW>
 clock=clock+sum(dt);phi=atan(v.lw*kEnd(right));
end

events=[0;clock];
for j=1:numel(phases)
 a=phases{j};events=[events;a.start;a.start+a.duration]; %#ok<AGROW>
 if strcmp(a.type,'move'),events=[events;a.start+a.times];end %#ok<AGROW>
end
t=unique([linspace(0,clock,N)';events]);M=numel(t);S=zeros(M,1);speed=S;accel=S;steering=S;omega=S;stationary=false(M,1);
for j=1:numel(phases)
 a=phases{j};if j==numel(phases),mask=t>=a.start;else,mask=t>=a.start&t<a.start+a.duration;end;local=t(mask)-a.start;
 if strcmp(a.type,'steer')
  S(mask)=a.s;stationary(mask)=true;steering(mask)=a.from+(a.to-a.from)*local/a.duration;omega(mask)=(a.to-a.from)/a.duration;
 else
  ix=discretize(local,[-inf;a.times(2:end-1);inf]);ds=a.ds;ac=(a.v(2:end).^2-a.v(1:end-1).^2)./(2*ds);
  elapsed=local-a.times(ix);owner=a.owners(ix);
  primitiveLocal=a.localStart(ix)+a.v(ix).*elapsed+.5*ac(ix).*elapsed.^2;
  primitiveLocal=min(max(primitiveLocal,0),len(owner));S(mask)=ends(owner)+primitiveLocal;
  speed(mask)=a.gear*(a.v(ix)+ac(ix).*elapsed);accel(mask)=a.gear*ac(ix);
  kappa=u(owner,2)+primitiveLocal.*u(owner,3)+.5*rho(owner).*primitiveLocal.^2;
  sigma=u(owner,3)+rho(owner).*primitiveLocal;
  steering(mask)=atan(v.lw*kappa);omega(mask)=v.lw*sigma.*abs(speed(mask))./(1+(v.lw*kappa).^2);
 end
end
S=min(max(S,0),ends(end));
% A phase-end quadratic can overshoot its exact mileage by a few ulps.
% Normalize only roundoff; a genuine backwards mileage is an error.
assert(all(diff(S)>=-128*eps(max(1,ends(end)))),'Nonmonotone path-clock mileage exceeds roundoff.');
S=cummax(S);poses=sample(S);
speed([1 end])=0;steering(1)=0;
q=struct('t',t,'x',poses(:,1),'y',poses(:,2),'theta',unwrap(poses(:,3)),'v',speed,'phi',steering,'a',accel,'omega',omega);
if steeringJump,q.geometric_steering=true;end
peak=[max(abs(q.v)),max(abs(q.phi)),max(abs(q.omega)),max(abs(q.a))];
assert(all(peak<=[v.vmax,v.phimax,v.wmax,v.amax]+1e-7), ...
 sprintf('Path clock peaks [v, phi, omega, a] = [%.17g %.17g %.17g %.17g].',peak));
end
