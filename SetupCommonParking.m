function root = SetupCommonParking()
% Add the shared code, each planner's public entry points and the native build.
root = fileparts(mfilename('fullpath'));
wanted = {root,fullfile(root,'common'),fullfile(root,'evaluation')};
native = getenv('COMMONPARKING_NATIVE_DIR');
if isempty(native)
    native = fullfile(tempdir,'CommonParking','native',computer('arch'));
end
if isfolder(native)
    wanted{end+1}=native;
    % All geometry modules in a configured build share the same directory.
    for tag={'HC','HCR','CC','BL_DIJKSTRA','BICCHI_TANGENTS','HJBA'}
        key=['COMMONPARKING_' tag{1} '_DIR'];
        if ~strcmpi(getenv(key),native),setenv(key,native);end
    end
end
folders = dir(fullfile(root,'planners'));
for k = 1:numel(folders)
    if folders(k).isdir && ~startsWith(folders(k).name,'.')
        wanted{end+1} = fullfile(folders(k).folder,folders(k).name); %#ok<AGROW>
    end
end
% Avoid invalidating the path cache on repeated calls.
present = strsplit(path,pathsep);
normalise = @(p) lower(strrep(string(p),'\','/'));
missing = ~ismember(normalise(wanted),normalise(present));
if any(missing),addpath(wanted{missing});end
end
