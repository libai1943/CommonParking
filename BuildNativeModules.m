function BuildNativeModules(zigExecutable)
% Compile the fourteen C++ geometry modules. PointPotentialOCP also needs build_full.ps1.
if nargin<1,zigExecutable='';end
SetupCommonParking();
builders={@BuildHCSteer,@BuildHCRSteer,@BuildCCSteer,@BuildBIAGT,@BuildBicchiTangents, ...
          @BuildBLDijkstra,@BuildDPGrid,@BuildGraphBellman,@BuildHJBA, ...
          @BuildGuoStrategy,@BuildGHA,@BuildDirectMap,@BuildWadaPPR,@BuildSobol};
for k=1:numel(builders)
 fprintf('Compiling %s\n',func2str(builders{k}));builders{k}(zigExecutable);
end
end
