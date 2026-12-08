function BuildNativeModules(zigExecutable)
% Compile optional native geometry before benchmarking.
if nargin<1,zigExecutable='';end
SetupCommonParking();
BuildHCSteer(zigExecutable);
BuildCCSteer(zigExecutable);
BuildLatticeGraph(zigExecutable);
BuildBLDijkstra(zigExecutable);
BuildDPGrid(zigExecutable);
BuildHJBA(zigExecutable);
end
