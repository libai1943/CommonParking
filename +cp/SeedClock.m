function seconds=SeedClock(action,key,value)
% Charge an actually reused hybrid A* search once per input and attempt.
persistent files elapsed
if isempty(elapsed) || strcmp(action,'reset')
    files={}; elapsed=0;
end
switch action
    case 'charge'
        validateattributes(value,{'numeric'},{'real','scalar','finite','positive'});
        if ~any(strcmp(files,key))
            files{end+1}=key;
            elapsed=elapsed+value;
        end
    case {'read','reset'}
    otherwise
        error('Unknown initialization clock action.');
end
seconds=elapsed;
end
