function o=Tune(name,o)
% Fixed method-wide configurations; no change to the physical case.
switch name
 case 'HA_CG'
  o.search.clearance=.12;o.search.collisionStep=.01;o.search.maxSeconds=99;
  o.searchCurvatureFraction=.85;o.cg.constraintNodes=400;o.cg.validationClearance=.04;
 case 'RITP'
  o.searchCurvatureFraction=.8;o.search.clearance=.12;o.constraintNodes=400;
 case 'DL_IAPS_PJSO'
  o.searchCurvatureFraction=.8;o.search.clearance=.12;o.constraintNodes=400;
  o.clearance=.02;o.maxOptimizationSeconds=99;
 case 'LIOM'
  o.nodes=400;o.clearance=.02;o.maxWallSeconds=15;o.maxCpuSeconds=8;o.maxIterations=1500;
 case 'H_OBCA'
  o.nodes=400;o.clearance=.03;o.maxCpuSeconds=90;o.maxIterations=4000;
 case 'TDR_OBCA'
  o.nodes=400;o.maxCpuSeconds=90;
 case 'TriangleArea'
  o.nodes=400;o.maxCpuSeconds=90;
 case 'SE2_NMPC'
  o.intervals=399;o.clearance=.03;o.maxCpuSeconds=90;
 case 'IndirectOCP'
  o.nodes=400;o.maxSeconds=99;
 case 'PointPotentialOCP'
  o.nodes=400;o.maxSeconds=99;o.maxIterations=2000;
 case 'BOMP'
  o.nodes=400;o.maxCpuSeconds=90;
 case 'VPF'
  o.intervals=399;o.maxCpuSeconds=90;
 case 'TPCKC'
  o.nodes=400;o.maxCpuSeconds=90;
 case 'TEB'
  o.constraintNodes=400;o.minimumPoses=400;o.maximumPoses=400;o.maxSeconds=99;
 case 'DFTPAV_Path'
  o.constraintNodes=400;o.pieceDuration=2;o.maximumSeconds=99;
 case 'AnytimePSRO'
  o.nodes=400;o.maxCpuSeconds=90;
 case 'BiRRT_HC',o.seconds=99;
 case 'BiRRT_HCR',o.firstSolutionSeconds=99;o.refinementSeconds=99;
end
file=getenv('COMMONPARKING_TUNING');if isempty(file),file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'protocol','selected_settings.json');end
if ~isempty(file)&&isfile(file)
 all=jsondecode(fileread(file));if isfield(all,name),o=merge(o,all.(name));end
end
% The experiment grid is not a tuning parameter. Enforce it after overrides.
switch name
 case {'LIOM','H_OBCA','TDR_OBCA','TriangleArea','IndirectOCP','PointPotentialOCP','TPCKC','AnytimePSRO','SLiFS','STC'}
  o.nodes=400;
 case {'SE2_NMPC','HyperplaneOCP','VPF','Eta3'}
  o.intervals=399;
 case {'RITP','DL_IAPS_PJSO','DFTPAV_Path','BOMP','KinoDeform'}
  o.constraintNodes=400;
 case 'TEB'
  o.constraintNodes=400;o.minimumPoses=400;o.maximumPoses=400;
 case 'HA_CG'
  o.cg.constraintNodes=400;
end
o=cp.UniformGeometryOptions(o);
if ismember(string(name),["LIOM","STC","SLiFS","SmoothBiRRT"])
 parts=o.discPartitions;
 assert(isequal(parts(:),[4;2]),'Benchmark cover must be 4 by 2.');
end
end
function a=merge(a,b)
for f=fieldnames(b)'
 k=f{1};
 if isfield(a,k)&&isstruct(a.(k))&&isstruct(b.(k)),a.(k)=merge(a.(k),b.(k));
 else
  value=b.(k);
  if isfield(a,k)&&isnumeric(value)&&isnumeric(a.(k))&&isvector(value)&&isvector(a.(k))&&numel(value)==numel(a.(k)),value=reshape(value,size(a.(k)));end
  a.(k)=value;
 end
end
end
