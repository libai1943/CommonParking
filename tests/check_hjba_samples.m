function checked=check_hjba_samples(rawDirectory)
% Check raw HJBA records without running the reachability calculation again.
% Returns the number of trials that reached the sampling stage.
SetupCommonParking();
files=dir(fullfile(rawDirectory,'HJBA_??_??.mat'));
assert(~isempty(files),'No HJBA MAT records found.');
checked=0;
for k=1:numel(files)
    ids=sscanf(files(k).name,'HJBA_%d_%d.mat');
    record=load(fullfile(files(k).folder,files(k).name),'result');
    r=record.result;
    assert(strcmp(r.planner,'HJBA') && r.case_id==ids(1));
    assert(r.trial_seed==261210000+100*ids(1)+ids(2));
    g=r.diagnostics.stages.evidence;
    if ~isfield(g,'sample_indices')
        assert(~r.status.success,'Missing guidance on a successful HJBA trial.');
        continue
    end
    c=LoadCase(ids(1)); goal=c.task;
    speeds=cellfun(@(s)s.speed,g.stages);
    if strcmpi(c.family,'parallel')
        assert(isequal(sign(speeds(:)),[1;-1]),'Expected forward then reverse BRT.');
    else
        assert(isscalar(speeds)&&speeds<0,'Expected one reverse BRT.');
    end
    assert(g.sample_seed==r.trial_seed);
    assert(numel(g.sample_indices)==min(g.eligible_count,20));
    if isempty(g.sample_indices)
        assert(isempty(g.samples) && ~r.status.success);
        checked=checked+1;
        continue
    end
    assert(numel(unique(g.sample_indices))==numel(g.sample_indices));
    assert(all(g.sample_safe(:)) && all(g.sample_values(:)<=0));
    assert(all(g.samples(:,1)>=goal.xf & g.samples(:,2)>=goal.yf));
    n=g.grid_size(1);
    [i,j,h]=ind2sub(g.grid_size,g.sample_indices);
    x=linspace(g.bounds(1,1),g.bounds(2,1),n);
    y=linspace(g.bounds(1,2),g.bounds(2,2),n);
    theta=goal.thetaf+(-floor(n/2):floor(n/2))*(2*pi/n);
    reconstructed=[reshape(x(i),[],1),reshape(y(j),[],1),reshape(theta(h),[],1)];
    assert(isequal(size(reconstructed),size(g.samples)));
    assert(all(abs(reconstructed(:)-g.samples(:))<1e-10),'Sample indices disagree with poses.');
    checked=checked+1;
end
fprintf('Checked HJBA samples in %d of %d trials.\n',checked,numel(files));
end
