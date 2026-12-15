function ExportBatch(folder)
% Build the complete scoring index for RunReconditioned outputs in folder/native.
SetupCommonParking();
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'scoring'));
folder=char(java.io.File(char(folder)).getCanonicalPath());
methods=jsondecode(fileread(fullfile(root,'protocol','evaluated_methods.json')));
batch=struct('planner',{},'case_id',{},'trial',{},'seed',{},'source_file',{});
for m=1:numel(methods)
    for id=1:12
        for trial=1:methods(m).trials
            key=sprintf('%s_%02d_%02d',methods(m).planner,id,trial);
            stem=fullfile(folder,'native',key);
            assert(isfile([stem '.mat'])&&isfile([stem '.json']),'Missing native trial %s.',key);
            r=jsondecode(fileread([stem '.json']));
            assert(r.case_id==id && r.trial==trial && strcmp(r.planner,methods(m).planner));
            assert(r.seed==261210000+100*id+trial);
            batch(end+1)=struct('planner',r.planner,'case_id',id,'trial',trial,'seed',r.seed,'source_file',[stem '.mat']); %#ok<AGROW>
        end
    end
end
index=fullfile(folder,'jobs.json');
f=fopen(index,'w','n','UTF-8');assert(f>=0);
closer=onCleanup(@()fclose(f));fprintf(f,'%s',jsonencode(batch));clear closer
ExportSceneReferences(index,fullfile(folder,'receipts'));
end
