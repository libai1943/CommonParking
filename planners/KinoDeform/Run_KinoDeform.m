function [result,metadata]=Run_KinoDeform(caseId,trial,outputDir)
% One common raw run. Call SetupCommonParking once from the engine directory.
if nargin<2,trial=1;end
if nargin<3,outputDir="";end
[result,metadata]=RunRawPlanner('KinoDeform',caseId,trial,outputDir);
end
