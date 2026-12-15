function [samples,indices,commands,remainder]=MeshStates(states,time,inputs,duration,direction,vehicle,options)
targets=min(max(options.meshTimes,0),time(end));
indices=discretize(targets,time);
commandMap=repelem((1:size(inputs,1))',ceil(duration(:)/options.deformStep));
commands=commandMap(indices);
remainder=targets-time(indices);
samples=kdf.Step(states(indices,:),inputs(commands,:),remainder,direction,vehicle.lw);
end
