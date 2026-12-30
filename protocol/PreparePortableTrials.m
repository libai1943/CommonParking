function PreparePortableTrials(nativeDir,outputDir)
% Make separate archival copies of trials with machine-specific fields.
% Never change a measured output. Check the original MAT against the ledger
% with results/trial_evidence.py --create after preparing these copies.
nativeDir=char(nativeDir); outputDir=char(outputDir);
assert(isfolder(nativeDir),'Expected a run/native directory.');
assert(~isfolder(outputDir) && ~isfile(outputDir),'Choose a new output directory.');
files=dir(fullfile(nativeDir,'*.mat'));assert(~isempty(files),'No measured files.');
mkdir(outputDir); count=0;
for i=1:numel(files)
    name=files(i).name; data=load(fullfile(nativeDir,name),'result');
    [result,changed]=cleanFields(data.result);
    % Preserve public QP settings without a machine-specific MCOS object.
    if startsWith(name,'TDR_OBCA_') && isfield(result,'diagnostics') && ...
            isfield(result.diagnostics,'options') && isfield(result.diagnostics.options,'qp')
        qp=result.diagnostics.options.qp;
        if isa(qp,'optim.options.Quadprog')
            qpFields=properties(qp); params=struct();
            for j=1:numel(qpFields)
                key=qpFields{j}; params.(key)=qp.(key);
                assert(~isobject(params.(key)) && isequaln(params.(key),qp.(key)), ...
                    'Cannot export QP property %s.',key);
            end
            result.diagnostics.options.qp=params; changed=true;
        end
    end
    if ~changed,continue;end
    output=fullfile(outputDir,name);
    assert(~isfile(output),'Duplicate trial name.');
    save(output,'result','-v7');
    check=load(output,'result');
    assert(isequaln(result,check.result),'Portable serialization changed values in %s.',name);
    count=count+1;
end
fprintf('Inspected %d files. Validated %d portable MAT copies.\n',numel(files),count);
end

function [v,changed]=cleanFields(v)
changed=false;
if isstruct(v)
    names=fieldnames(v);
    for i=1:numel(v)
        for j=1:numel(names)
            key=names{j};
            if strcmp(key,'working_directory') && ~isempty(v(i).(key)) && ~isequal(v(i).(key),'.')
                v(i).(key)='.'; changed=true;
            else
                [value,edit]=cleanFields(v(i).(key));
                if edit,v(i).(key)=value;changed=true;end
            end
        end
    end
elseif ischar(v) && contains(v,'hsllib')
    clean=regexprep(v,'(''hsllib'': '')[^'']+('')','$1.$2');
    changed=~isequal(clean,v);v=clean;
elseif iscell(v)
    for i=1:numel(v)
        [value,edit]=cleanFields(v{i});
        if edit,v{i}=value;changed=true;end
    end
end
end
