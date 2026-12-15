function result = Plan(c)
cp.Budget('check');
options=stc.Config();result=cp.EmptyResult('STC',c.id,'trajectory');
raw=cp.InitialSearch(c,options.search);
result.solver.search_success=raw.success;
if ~raw.success,result.status.code='search_failed';result.status.message='Hybrid A* failed.';return;end
% The paper's initialization is Hybrid A* plus minimum-time longitudinal
% timing. It does not use the HA+CG smoother or insert stops at every arc.
initial=cp.OptimizationSeed(c,raw,options.nodes);
history=cell(0,1);
for k=1:size(options.discPartitions,1)
    partition=options.discPartitions(k,:);discs=cp.CoveringDiscs(c.vehicle,partition(1),partition(2));
    [boxes,corridors]=stc.DiscCorridors(c,initial,discs,options);
    entry=struct('corridors',corridors,'solver',struct());
    if corridors.success
        [candidate,solver]=stc.Solve(c,initial,boxes,discs,options);
        entry.solver=solver;result.solver=solver;result.solver.disc_count=discs.count;
        result.solver.search_success=raw.success;
        if ~isempty(candidate),result.trajectory=candidate;end
        if solver.success
            result.status=struct('success',true,'code','solved','message',solver.message);
            history{end+1}=entry;break; %#ok<AGROW>
        end
    end
    history{end+1}=entry; %#ok<AGROW>
end
if ~result.status.success
    result.status.code='optimization_failed';
    result.status.message='No successful STC solve with the fixed 4-by-2 body covering.';
end
result.diagnostics=struct('search',raw,'initial',initial,'attempts',{history},'options',options);
end
