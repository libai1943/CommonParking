function counts=AllocateKnots(lengths,N,minimum)
if nargin<3,minimum=3;end
lengths=lengths(:);K=numel(lengths);intervals=N-1;
assert(intervals>=(minimum-1)*K,'Too few nodes for the gear runs.');
want=max(lengths,1e-9)/sum(max(lengths,1e-9))*(intervals-(minimum-1)*K);
parts=floor(want)+(minimum-1);remaining=intervals-sum(parts);[~,order]=sort(want-floor(want),'descend');
parts(order(1:remaining))=parts(order(1:remaining))+1;counts=parts+1;
assert(sum(counts)-(K-1)==N);
end
