function records = RunNativeCases(outputDirectory)
% Native 12-case pass. Unified EvaluateResult is deliberately left to the host.
here=fileparts(mfilename('fullpath'));
root=fileparts(fileparts(fileparts(here)));addpath(root);SetupCommonParking();
if nargin<1,outputDirectory=fullfile(here,'artifacts','native12');end
if ~exist(outputDirectory,'dir'),mkdir(outputDirectory);end
records=repmat(struct('case_id',0,'success',false,'code','','message','', ...
    'native_time_s',0,'path_length_m',NaN,'native_endpoint_error',[], ...
    'collision_clearance_lower_bound_m',NaN),12,1);
for k=1:12
    c=LoadCase(k);timer=tic;result=guidance.Plan(c);elapsed=toc(timer);
    records(k).case_id=k;records(k).success=result.status.success;
    records(k).code=result.status.code;records(k).message=result.status.message;
    records(k).native_time_s=elapsed;
    if result.status.success
        records(k).path_length_m=result.path.s(end);
        records(k).native_endpoint_error=result.diagnostics.native_endpoint_error;
        records(k).collision_clearance_lower_bound_m=result.diagnostics.collision_certificate.minimum_sample_gap;
    end
    save(fullfile(outputDirectory,sprintf('Case%02d.mat',k)),'result','c');
    fprintf('GuidanceRules %02d: %s (%0.6f s)\n',k,result.status.code,elapsed);
end
fid=fopen(fullfile(outputDirectory,'native12.json'),'w','n','UTF-8');
assert(fid>=0);cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(records,PrettyPrint=true));
end
