function PrepareHJBAOffline(folder)
SetupCommonParking();if nargin<1,folder=fullfile(fileparts(mfilename('fullpath')),'data','hjba_guidance_1cm');end;cp.Budget('stop');setenv('COMMONPARKING_HJBA_GUIDANCE','');
native=fullfile(tempdir,'CommonParking','hjba',computer('arch'));if isfolder(native),addpath(native);end
if ~isfolder(folder),mkdir(folder);end
for id=1:12
 file=fullfile(folder,sprintf('Case%d.mat',id));if isfile(file),continue;end
 c=cp.PlanningCase(LoadCase(id));o=hjba.Config();clock=tic;
 [~,base_report,grid,value,safe]=hjba.Guidance(c,o);
 eligible=find(value<=0&safe);[ix,iy,it]=ind2sub(size(safe),eligible);
 candidate_poses=[grid.x(ix)',grid.y(iy)',grid.theta(it)'];
 offline_wall_s=toc(clock);task=c.task;obstacle=c.obstacle;vehicle=c.vehicle;config=rmfield(o,'seedBase');save(file,'candidate_poses','base_report','offline_wall_s','task','obstacle','vehicle','config','-v7');
 fprintf('Offline HJBA %d: %d candidate states, %.3f s\n',id,numel(eligible),offline_wall_s);
end
setenv('COMMONPARKING_HJBA_GUIDANCE',folder);
end
