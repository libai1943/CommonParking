function CaptureQueue(folder,list)
% One sequential queue per MATLAB process. Distinct workers own distinct calls.
SetupCommonParking();maxNumCompThreads(1);
if ~isfolder(folder),mkdir(folder);end
tasks=readlines(list);tasks=tasks(strlength(tasks)>0);
for k=1:numel(tasks)
 if isfile(fullfile(folder,'STOP')),break;end
 key=char(tasks(k)); parts=regexp(key,'^([A-Za-z0-9_]+)_(\d{2})_(\d{2})$','tokens','once');
 assert(~isempty(parts));dst=fullfile(folder,key);
 if isfile(fullfile(dst,'ready.json')),continue;end
 if isfolder(dst),error('Inspect incomplete call before resuming: %s',dst);end
 fprintf('BEGIN %s %s\n',key,char(datetime('now')));
 try
  CaptureCall(dst,parts{1},str2double(parts{2}),str2double(parts{3}));
 catch ex
  if ~isfolder(dst),mkdir(dst);end
  report=getReport(ex,'extended','hyperlinks','off');disp(report);
  f=fopen(fullfile(dst,'error.txt'),'w','n','UTF-8');fprintf(f,'%s',report);fclose(f);
  rethrow(ex)
 end
end
disp('QUEUE FINISHED');
end
