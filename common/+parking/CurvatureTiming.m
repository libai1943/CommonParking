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
kEnd=u(:,2)+len.*u(:,3)+.5*len.^2.*rho;cuts=[1;find(diff(direction)~=0|abs(kEnd(1:end-1)-u(2:end,2))>1e-8)+1;size(u,1)+1];
phases={};clock=0;phi=0;
for run=1:numel(cuts)-1
 left=cuts(run);right=cuts(run+1)-1;next=atan(v.lw*u(left,2));duration=abs(next-phi)/v.wmax;
 if duration>1e-10
  phases{end+1}=struct('type','steer','start',clock,'duration',duration,'s',ends(left),'from',phi,'to',next);clock=clock+duration; %#ok<AGROW>
 end
 mileage=ends(left);caps=[];
 for j=left:right
  sharpnessResolution=.01*(spacing/.01);
  count=max([2,ceil(len(j)/spacing),ceil(abs(rho(j))*len(j)/sharpnessResolution)]);
  s=linspace(ends(j),ends(j+1),count+1)';local=s-ends(j);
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
 end
 ds=diff(mileage);nodeCap=min([Inf;caps],[caps;Inf]);speed=nodeCap;speed([1 end])=0;
 for j=2:numel(mileage),speed(j)=min(speed(j),sqrt(speed(j-1)^2+2*v.a_accel*ds(j-1)));end
 for j=numel(mileage)-1:-1:1,speed(j)=min(speed(j),sqrt(speed(j+1)^2+2*v.a_brake*ds(j)));end
 dt=2*ds./(speed(1:end-1)+speed(2:end));assert(all(isfinite(dt))&&all(dt>0));
 phases{end+1}=struct('type','move','start',clock,'duration',sum(dt),'s',mileage,'v',speed,'times',[0;cumsum(dt)],'gear',direction(left)); %#ok<AGROW>
 clock=clock+sum(dt);phi=atan(v.lw*kEnd(right));
end
duration=abs(phi)/v.wmax;
if duration>1e-10,phases{end+1}=struct('type','steer','start',clock,'duration',duration,'s',ends(end),'from',phi,'to',0);clock=clock+duration;end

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
  ix=discretize(local,[-inf;a.times(2:end-1);inf]);h=diff(a.times);ds=diff(a.s);ac=(a.v(2:end).^2-a.v(1:end-1).^2)./(2*ds);
  elapsed=local-a.times(ix);S(mask)=a.s(ix)+a.v(ix).*elapsed+.5*ac(ix).*elapsed.^2;
  speed(mask)=a.gear*(a.v(ix)+ac(ix).*elapsed);accel(mask)=a.gear*ac(ix);
 end
end
S=min(max(S,0),ends(end));poses=sample(S);moving=~stationary;
ix=discretize(S,[-inf;ends(2:end-1);inf]);local=S-ends(ix);kappa=u(ix,2)+local.*u(ix,3)+.5*rho(ix).*local.^2;steering(moving)=atan(v.lw*kappa(moving));
sigma=u(ix,3)+rho(ix).*local;omega(moving)=v.lw*sigma(moving).*abs(speed(moving))./(1+(v.lw*kappa(moving)).^2);
speed([1 end])=0;steering([1 end])=0;
q=struct('t',t,'x',poses(:,1),'y',poses(:,2),'theta',unwrap(poses(:,3)),'v',speed,'phi',steering,'a',accel,'omega',omega);
assert(max(abs(q.v))<=v.vmax+1e-7&&max(abs(q.phi))<=v.phimax+1e-7&&max(abs(q.omega))<=v.wmax+1e-7&&max(abs(q.a))<=v.amax+1e-7);
end
