function [q,gear,s]=SampleArcs(start,pp,N)
ends=[0;cumsum(abs(pp(:,1)))];cuts=[1;find(diff(sign(pp(:,1)))~=0)+1;size(pp,1)+1];
counts=cp.AllocateKnots(diff(ends(cuts)),N);s=[];gear=[];
for k=1:numel(counts)
 local=linspace(ends(cuts(k)),ends(cuts(k+1)),counts(k))';
 if k>1,local=local(2:end);end
 s=[s;local];gear=[gear;repmat(sign(pp(cuts(k),1)),counts(k)-1,1)]; %#ok<AGROW>
end
q=cp.ArcPose(start,pp,s);
end
