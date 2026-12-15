function [poses,directions,mileage,clock]=TimeSampleArcs(start,primitives,vehicle,number)
ends=[0;cumsum(abs(primitives(:,1)))];
cuts=[1;find(diff(sign(primitives(:,1)))~=0)+1;size(primitives,1)+1];
lengths=diff(ends(cuts));
gears=sign(primitives(cuts(1:end-1),1));
clock=cp.ReferenceClock(lengths,gears,vehicle,number,5);
mileage=zeros(number,1);
directions=zeros(number-1,1);
offset=0;
for phase=1:numel(lengths)
    indices=offset+(1:clock.counts(phase));
    mileage(indices)=ends(cuts(phase))+clock.progress{phase}*lengths(phase);
    mileage(indices(end))=ends(cuts(phase+1));
    directions(indices(1:end-1))=gears(phase);
    offset=indices(end)-1;
end
assert(all(diff(mileage)>0));
poses=cp.ArcPose(start,primitives,mileage);
end
