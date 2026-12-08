function result=Run_TDR_OBCA(caseId)
% Run this planner on one immutable CommonParking case.
if nargin<1,caseId=1;end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));addpath(root);
result=RunPlanner('TDR_OBCA',caseId);
end
