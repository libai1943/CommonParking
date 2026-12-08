function result=Run_DPGrid(caseId)
% Run this planner on one immutable CommonParking case.
if nargin<1,caseId=1;end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));addpath(root);
result=RunPlanner('DPGrid',caseId);
end
