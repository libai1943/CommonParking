function PrepareNeuralTopology(folder)
SetupCommonParking();cp.Budget('stop');
if nargin<1,folder=getenv('COMMONPARKING_NEURAL_CACHE');end
if isempty(folder),folder=fullfile(fileparts(mfilename('fullpath')),'data','neural_field_1cm');end
if ~isfolder(folder),mkdir(folder);end
for id=1:12
 file=fullfile(folder,sprintf('Case%d.mat',id));if isfile(file),continue;end
 clock=tic;data=neuralfield.NeuralFieldTopology(cp.PlanningCase(LoadCase(id)));offline_wall_s=toc(clock);
 save(file,'data','offline_wall_s','-v7');fprintf('Neural topology %d: %d neurons, %.3f s\n',id,data.count,offline_wall_s);
end
end
