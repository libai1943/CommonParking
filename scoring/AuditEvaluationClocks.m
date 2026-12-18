function AuditEvaluationClocks(folder)
SetupCommonParking();cp.Budget('stop');addpath(fullfile(fileparts(mfilename('fullpath')),'evaluation_timing'),'-begin');
if ~isfolder(folder),mkdir(folder);end
c=LoadCase(1);c.task=struct('x0',0,'y0',0,'theta0',0,'xf',0,'yf',0,'thetaf',0);v=c.vehicle;
types={'hc','hcr'};sets={[.2 0 1;15 .2 0;-.2 -.2 1;-3 0 0],[.2 0 0 10;15 .2 0 0;-.2 -.2 2 -10;-3 0 0 0]};reports=cell(2,1);
for test=1:2
u=sets{test};p=struct('native_curvature',struct('type',types{test},'start',[0 0 0 0],'controls',u));
q=parking.CurvatureTiming(c,p,30001);fine=parking.CurvatureTiming(c,p,30001,.005);
assert(abs(q.t(end)/fine.t(end)-1)<.003,'Local path clock is insufficiently refined.');
% Primitive boundaries are explicit mileage events on the supplied path.
S=[0;cumsum(abs(u(:,1)))];startPose=p.native_curvature.start;
if strcmp(types{test},'hc'),anchors=hc_steer_mex('sample',startPose,u,S);
else,anchors=hcr_steer_mex('sample',startPose,u,S);end
defect=0;
for k=1:size(anchors,1)
 err=max(abs([q.x-anchors(k,1),q.y-anchors(k,2),atan2(sin(q.theta-anchors(k,3)),cos(q.theta-anchors(k,3)))]),[],2);
 defect=max(defect,min(err));
end
assert(defect<1e-7,'Path clock lost a supplied geometry boundary.');
assert(max(abs(q.v))>2,'Straight/circular sections remain unnecessarily capped by an unrelated clothoid.');
active=find(abs(q.v)>1e-8);gear=sign(q.v(active));changes=find(diff(gear)~=0);
for j=changes',assert(any(abs(q.v(active(j):active(j+1)))<1e-8));end
report=struct('synthetic_only',true,'passed',true,'native_geometry_unchanged',true, ...
 'native_knot_maximum_error',defect,'local_speed_envelope_spacing_m',.01, ...
 'duration_s',q.t(end),'refined_duration_s',fine.t(end),'maximum_speed_m_s',max(abs(q.v)), ...
 'maximum_steering_rate_rad_s',max(abs(q.omega)),'stationary_gear_reversals_verified',true);
report.geometry_type=types{test};reports{test}=report;
save(fullfile(folder,[upper(types{test}) '_ContinuousCurvatureFixture.mat']),'q','report','-v7');
disp(report);
end
file=fopen(fullfile(folder,'continuous_curvature_clock_check.json'),'w','n','UTF-8');fwrite(file,jsonencode(reports),'char');fclose(file);

% A rest-to-rest task does not prescribe a final wheel angle. None of the
% path clocks may add an unrequested stationary steering reset after arrival.
curvature=.1;lengthM=2;angle=atan(v.lw*curvature);
profile=cpe.LongitudinalProfile(lengthM,v.vmax,v.a_accel,v.a_brake);
expected=abs(angle)/v.wmax+profile.tf;
raw=struct('primitives',[lengthM curvature]);
arc=parking.StoppedSteeringTiming(c,raw,30001);
s=[0;lengthM/2;lengthM];pose=parking.IntegratePrimitive([0 0 0],s,curvature);
p=struct('s',s,'x',pose(:,1),'y',pose(:,2),'theta',pose(:,3), ...
 'phi',repmat(angle,3,1),'gear',[1;1],'cusp_indices',[1;3]);
sampled=parking.SampledCurvatureTiming(c,p,30001);
hc=struct('native_curvature',struct('type','hc','start',[0 0 0 curvature],'controls',[lengthM curvature 0]));
hcr=struct('native_curvature',struct('type','hcr','start',[0 0 0 curvature],'controls',[lengthM curvature 0 0]));
paths={arc,sampled,parking.CurvatureTiming(c,hc,30001),parking.CurvatureTiming(c,hcr,30001)};
for k=1:numel(paths)
 q=paths{k};assert(abs(q.phi(end)-angle)<1e-10,'The clock changed a free terminal steering angle.');
 assert(abs(q.t(end)-expected)<1e-4,'The clock added unrequested terminal steering time.');
 assert(max(abs(q.v([1 end])))<1e-8&&abs(q.phi(1))<1e-8);
 assert(max(abs(q.omega))<=v.wmax+1e-7&&max(abs(q.a))<=v.amax+1e-7);
end
terminal=struct('synthetic_only',true,'passed',true,'terminal_steering_free',true, ...
 'verified_clocks',{{'circular','sampled','hc','hcr'}},'terminal_steering_rad',angle, ...
 'duration_s',expected,'unrequested_terminal_reset_time_s',0);
file=fopen(fullfile(folder,'free_terminal_steering_check.json'),'w','n','UTF-8');fwrite(file,jsonencode(terminal),'char');fclose(file);
disp(terminal);
% In a forward run, curvature changes cannot create extra stops. At the
% single reversal the reference must reach rest before changing direction.
arcs=struct('primitives',[2 .1;2 -.1;2 .05;-2 -.15;-2 .08]);
for test=1:3
 if test==1
  q=cpe.CircularPathClock(c,arcs,30001);
  assert(q.geometric_steering && abs(q.phi(end)-atan(v.lw*arcs.primitives(end,2)))<1e-9);
 elseif test==2,q=cp.GearRunTiming(c,arcs,30001,false);
 else,q=cp.GearRunTiming(c,arcs,400,true);end
 moving=abs(q.v)>1e-8;begin=find(diff([false;moving])==1);last=find(diff([moving;false])==-1);
 assert(numel(begin)==2 && q.v(begin(1))>0 && q.v(begin(2))<0 && last(1)+1<begin(2));
 assert(abs(q.phi(1))<1e-8 && max(abs(q.v([1 end])))<1e-8);
 assert(max(abs(diff(q.v)./diff(q.t)))<=v.amax+1e-7);
 assert(max(abs(diff(q.phi)))>.1);
 expected=atan(v.lw*arcs.primitives(:,2));assert(all(min(abs(q.phi(moving)-expected'),[],2)<1e-9));
 if test==3,assert(numel(q.t)==400 && max(abs(diff(diff(q.t))))<1e-8);end
end
end
