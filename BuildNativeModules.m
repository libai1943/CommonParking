function BuildNativeModules(zigExecutable)
% Compile the MATLAB geometry modules in a separate build directory.
if nargin<1,zigExecutable='';end
native=getenv('COMMONPARKING_NATIVE_DIR');
if isempty(native)
    native=fullfile(tempdir,'CommonParking','native',computer('arch'));
    setenv('COMMONPARKING_NATIVE_DIR',native);
end
if ~isfolder(native),mkdir(native);end
for tag={'HC','HCR','CC','BL_DIJKSTRA','BICCHI_TANGENTS','HJBA'}
    setenv(['COMMONPARKING_' tag{1} '_DIR'],native);
end
SetupCommonParking();
builders={@BuildHCSteer,@BuildHCRSteer,@BuildCCSteer,@BuildGuoStrategy,...
          @BuildGHA,@BuildDirectMap,@BuildWadaPPR,...
          @BuildBLDijkstra,@BuildBicchiTangents,@BuildHJBA};
for k=1:numel(builders)
    fprintf('Compiling %s\n',func2str(builders{k}));
    builders{k}(zigExecutable);
end
rehash
end
