function times=GearTimes(ref,path)
% Gear-run time boundaries from the actual common seed, including steering
% dwell. This replaces inversion of the obsolete single-profile time law.
assert(strcmp(ref.kind,'trajectory'),'The common seed must be timed.');
t=ref.data.t(:);velocity=ref.data.v(:);moving=find(abs(velocity)>1e-8);
assert(~isempty(moving),'The seed contains no motion.');
direction=sign(velocity(moving));cuts=[1;find(diff(direction)~=0)+1;numel(moving)+1];
expected=sign(path.gear(path.cusp_indices(1:end-1)));
assert(numel(cuts)-1==numel(expected)&&all(direction(cuts(1:end-1))==expected(:)), ...
 'Timed seed direction runs differ from the raw path.');
times=zeros(numel(cuts),1);times(end)=t(end);
for j=2:numel(cuts)-1
 left=moving(cuts(j)-1);right=moving(cuts(j));stationary=(left+1:right-1)';
 if isempty(stationary)
  times(j)=interp1(velocity([left right]),t([left right]),0);
 else
  assert(all(abs(velocity(stationary))<=1e-8));
  times(j)=(t(stationary(1))+t(stationary(end)))/2;
 end
end
assert(all(diff(times)>0));
end
