function ExportTimedCandidates(items,outputFolder)
% Only the candidate experiment needs an interior speed sample on very short runs.
% Restore the normal reference clock before the next planner call.
root=SetupCommonParking();
addpath(fullfile(root,'scoring'));
prior=path;
cleanup=onCleanup(@()path(prior)); %#ok<NASGU>
clockRoot=fullfile(fileparts(mfilename('fullpath')),'timing');
addpath(clockRoot,'-begin');
assert(strcmpi(which('cpe.CircularPathClock'),fullfile(clockRoot,'+cpe','CircularPathClock.m')), ...
       'The Figure 10 reference clock is unavailable.');
ExportSceneReferences(items,outputFolder);
end
