function records = TestOutputAdapter()
% Validate the adapter on frozen native paths, without rerunning feedback.
here=fileparts(mfilename('fullpath'));root=fileparts(fileparts(fileparts(here)));
addpath(root);SetupCommonParking();folder=fullfile(here,'artifacts','native12');
out=fullfile(here,'artifacts','export12');if ~exist(out,'dir'),mkdir(out);end
records=repmat(struct('case_id',0,'native_success',false,'export_success',false, ...
    'code','','schema',struct(),'adapter',struct(),'midpoint_clear',false, ...
    'minimum_midpoint_gap',NaN),12,1);
for i=1:12
    st=load(fullfile(folder,sprintf('Case%02d.mat',i)));native=st.result;c=st.c;
    result=feedbackparking.ResampleResult(native,c,0.001);
    records(i).case_id=i;records(i).native_success=native.status.success;
    records(i).export_success=result.status.success;records(i).code=result.status.code;
    check=cpe.ValidateResult(result,c,BenchmarkConfig());records(i).schema=check;
    if native.status.success
        assert(result.status.success&&check.valid,check.message);
        records(i).adapter=result.diagnostics.output_adapter;
        p=result.path;sm=(p.s(1:end-1)+p.s(2:end))/2;
        q=interp1(p.s,[p.x,p.y,p.theta],sm,'linear');
        [safe,gap]=parking.FootprintClearance(q,c,0);
        records(i).midpoint_clear=safe;records(i).minimum_midpoint_gap=min(gap);
        assert(safe,'Midpoint full-body collision after export.');
        assert(records(i).adapter.maximum_position_interpolation_error_m<1e-5);
        assert(records(i).adapter.maximum_heading_interpolation_error_rad<1e-5);
        assert(records(i).adapter.maximum_export_curvature_per_m<=tan(c.vehicle.phimax)/c.vehicle.lw+1e-10);
        fprintf('Export %02d: valid, %d samples, xy error %.3g m, heading error %.3g rad, curvature error %.3g /m\n', ...
            i,numel(p.s),records(i).adapter.maximum_position_interpolation_error_m, ...
            records(i).adapter.maximum_heading_interpolation_error_rad,records(i).adapter.maximum_curvature_interpolation_error_per_m);
    else
        assert(strcmp(check.code,'planner_failed'),'A native failure changed meaning.');
    end
    save(fullfile(out,sprintf('Case%02d.mat',i)),'result','c');
end
fid=fopen(fullfile(out,'output_adapter_audit.json'),'w','n','UTF-8');fprintf(fid,'%s\n',jsonencode(records,PrettyPrint=true));fclose(fid);
end
