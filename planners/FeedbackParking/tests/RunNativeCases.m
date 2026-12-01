function records = RunNativeCases()
here=fileparts(mfilename('fullpath'));root=fileparts(fileparts(fileparts(here)));
addpath(root);SetupCommonParking();out=fullfile(here,'artifacts','native12');
if ~exist(out,'dir'),mkdir(out);end
records=repmat(struct('case_id',0,'name','','applicable',false,'geometry',struct(), ...
    'success',false,'code','','message','','native_time_s',NaN,'length',NaN, ...
    'cusps',NaN,'endpoint_error',[]),12,1);
for k=1:12
    c=LoadCase(k);g=feedbackparking.CommonGeometry(c);result=feedbackparking.Plan(c,feedbackparking.Config(),g);
    records(k).case_id=k;records(k).name=c.name;records(k).geometry=g;
    records(k).applicable=g.applicable;records(k).success=result.status.success;
    records(k).code=result.status.code;records(k).message=result.status.message;
    records(k).native_time_s=result.computation_time_s;
    if result.status.success
        records(k).length=result.path.s(end);records(k).cusps=nnz(diff(result.path.gear));
        records(k).endpoint_error=result.diagnostics.native_endpoint_error;
    end
    save(fullfile(out,sprintf('Case%02d.mat',k)),'result','c','g');
    fprintf('FeedbackParking %02d: %s (%0.3f s)\n',k,result.status.code,result.computation_time_s);
end
fid=fopen(fullfile(out,'native12.json'),'w','n','UTF-8');fprintf(fid,'%s\n',jsonencode(records,PrettyPrint=true));fclose(fid);
end
