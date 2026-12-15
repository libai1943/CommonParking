function clock=ReferenceClock(lengths,gears,vehicle,totalNodes,minimumNodes)
lengths=lengths(:);
gears=gears(:);
assert(all(lengths>0)&&numel(gears)==numel(lengths)&&all(abs(gears)==1));
profiles=cell(size(lengths));
durations=zeros(size(lengths));
for phase=1:numel(lengths)
    if gears(phase)>0,cap=vehicle.v_forward;else,cap=vehicle.v_reverse;end
    profiles{phase}=cpe.LongitudinalProfile(lengths(phase),cap,vehicle.a_accel,vehicle.a_brake);
    durations(phase)=profiles{phase}.tf;
end
counts=cp.AllocateKnots(durations,totalNodes,minimumNodes);
step=max(durations./(counts-1));
progress=cell(size(lengths));
for phase=1:numel(lengths)
    localTime=linspace(0,durations(phase),counts(phase))';
    progress{phase}=cpe.LongitudinalAt(profiles{phase},localTime)/lengths(phase);
    progress{phase}([1 end])=[0;1];
end
clock=struct('counts',counts,'interval_s',step,'durations',(counts-1)*step, ...
    'progress',{progress},'seed_minimum_duration_s',durations);
end
