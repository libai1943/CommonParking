function seed = TrialSeed(defaultSeed)
% Preserve each planner's default seed outside the repeat experiment.
trial = getenv('COMMONPARKING_REPEAT_SEED');
if isempty(trial)
    seed = defaultSeed;
else
    seed = str2double(trial);
    validateattributes(seed,{'double'},{'scalar','integer','>=',0,'<',2^32});
end
end
