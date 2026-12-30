function test_trial_seeds()
% Run from the repository root after addpath('tests').
before=rng;
outside=getenv('COMMONPARKING_REPEAT_SEED');
seeds=zeros(12,30);
for k=1:12
    for t=1:30
        [guard,seed]=cp.BeginTrial(k,t);
        seeds(k,t)=seed;
        assert(seed==261210000+100*k+t && cp.TrialSeed(7)==seed);
        reference=RandStream('mt19937ar','Seed',seed);
        assert(isequal(rand(1,3),rand(reference,1,3)));
        state=rng;
        [nested,second]=cp.BeginTrial(k,mod(t,30)+1);
        assert(second~=seed && cp.TrialSeed(7)==second);
        clear nested
        assert(isequal(rng,state) && cp.TrialSeed(7)==seed);
        clear guard
        assert(isequal(rng,before) && strcmp(getenv('COMMONPARKING_REPEAT_SEED'),outside));
    end
end
assert(numel(unique(seeds))==numel(seeds));
try
    interruptedTrial();
catch problem
    assert(strcmp(problem.identifier,'CommonParking:TrialTest'));
end
assert(isequal(rng,before) && strcmp(getenv('COMMONPARKING_REPEAT_SEED'),outside));
end

function interruptedTrial()
guard=cp.BeginTrial(1,2); %#ok<NASGU>
error('CommonParking:TrialTest','Test restoring state after an exception.');
end
