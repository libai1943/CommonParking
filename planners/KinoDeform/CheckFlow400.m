function report=CheckFlow400()
example=cp.PlanningCase(LoadCase(1));vehicle=example.vehicle;
previous=rng;restore=onCleanup(@()rng(previous));rng(121522);
report=struct('test_count',0,'state_error',0,'derivative_error',0,'shot_error',0);
for test=1:12
 root=[randn(1,2),randn,.1*randn,.01*randn];
 count=10;if test>=11,count=1;end
 inputs=[.2*randn(count,1),.05*randn(count,1)];
 duration=.4+rand(count,1)*1.2;direction=1-2*mod(test,2);
 [states,times,derivatives,commands]=kdf.Rollout(root,inputs,duration,direction,vehicle,.04);
 current=root;sampleMap=zeros(5,2*size(inputs,1));
 for slot=1:numel(commands)
  command=commands(slot);
  dt=duration(command)/ceil(duration(command)/.04);
  [current,stateMap,inputMap]=kdf.Step(current,inputs(command,:),dt,direction,vehicle.lw);
  sampleMap=stateMap*sampleMap;
  columns=2*command-1:2*command;
  sampleMap(:,columns)=sampleMap(:,columns)+inputMap;
  report.state_error=max(report.state_error,max(abs(current-states(slot+1,:))));
  report.derivative_error=max(report.derivative_error,max(abs(sampleMap-derivatives(:,:,slot+1)),[],'all'));
 end
 assert(abs(times(end)-sum(duration))<1e-10);
 intervals=ceil(max(duration)/.04);
 shots=kdf.Flow(root,inputs(:,1)',inputs(:,2)',repmat(direction*duration'/intervals,intervals,1),vehicle.lw);
 current=repmat(root,size(inputs,1),1);
 for slot=1:intervals
  current=kdf.Step(current,inputs,duration/intervals,direction,vehicle.lw);
  batch=reshape(shots(slot+1,:,:),5,[])';
  report.shot_error=max(report.shot_error,max(abs(current-batch),[],'all'));
 end
 report.test_count=report.test_count+1;
end
disp(report);
assert(report.state_error<1e-10&&report.derivative_error<1e-8&&report.shot_error<1e-10);
end
