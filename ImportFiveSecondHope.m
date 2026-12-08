function ImportFiveSecondHope(nativeDir,outputDir)
SetupCommonParking();cp.Budget('stop');files=dir(fullfile(nativeDir,'HOPE_*.json'));
for f=files'
 n=jsondecode(fileread(fullfile(f.folder,f.name)));target=fullfile(outputDir,erase(f.name,'.json'));
 if isfile([target '.json']),continue;end
 c=LoadCase(n.case_id);r=cp.EmptyResult('HOPE',c.id,'path');clock=tic;
 r.status=struct('success',n.success,'code',['hope_' lower(n.status)],'message','Author SAC/RS policy with the common terminal threshold.');
 if n.success&&~isempty(n.primitives)
  r.path=cp.PathFromArcs([c.task.x0 c.task.y0 c.task.theta0],n.primitives,c.vehicle,.05);
 end
 r.computation_time_s=n.seconds+toc(clock);r.diagnostics=n;
 if r.computation_time_s>5,r.status.success=false;r.status.code='planning_deadline_exceeded';end
 result=r;save([target '.mat'],'result','-v7');
 row=struct('planner','HOPE','case_id',c.id,'trial',n.trial,'seed',n.seed,'budget_ms',5000, ...
  'planning_wall_s',r.computation_time_s,'planner_status',r.status);
 stream=fopen([target '.json'],'w','n','UTF-8');fwrite(stream,jsonencode(row),'char');fclose(stream);
end
end
